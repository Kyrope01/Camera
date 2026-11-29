package com.vayunmathur.camera.platform

import com.vayunmathur.camera.domain.PanoInfo

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Matrix
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import com.vayunmathur.library.log.Log
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.withContext
import java.io.ByteArrayOutputStream
import com.vayunmathur.camera.data.MediaStoreSaver
import com.vayunmathur.camera.domain.PanoXmp
import com.vayunmathur.camera.data.SafDocuments
import com.vayunmathur.camera.data.SaveTarget

/**
 * Drives the panorama sweep with a guide-dot system: the user aligns the reticle to
 * each target dot and a frame is captured when steady on it. Frames are stored
 * JPEG-compressed and fed to the native [StitchNative] Rust stitcher (OpenCV-free).
 * Dot state and the alignment decisions live in [PanoramaDotTracker] /
 * [PanoramaDotLayout]; this class owns the frames, the native session and the
 * output. Two layouts share the same capture + stitch path; only the dot grid, the
 * frame source, and the output projection differ:
 *
 *  - flat ring (`grid = false`): 12 dots spaced 30° in yaw, frames sampled from the
 *    analysis stream, equirectangular canvas cropped to a cylindrical band and
 *    tagged as a GPano panorama;
 *  - Gigapixel grid (`grid = true`): a 4×3 grid of *full-resolution stills*
 *    requested from the camera, composited onto a rectilinear (perspective) canvas
 *    at the sensor's native ratio — one very high resolution ordinary photo, with
 *    no panoramic tagging.
 */
class PanoramaEngine(private val context: Context) : SensorEventListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val gyroscope = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)

    private val _isSweeping = MutableStateFlow(false)
    val isSweeping = _isSweeping.asStateFlow()

    private val _isStitching = MutableStateFlow(false)
    val isStitching = _isStitching.asStateFlow()

    private val _frameCount = MutableStateFlow(0)
    val frameCount = _frameCount.asStateFlow()

    private val _sweepAngle = MutableStateFlow(0f)
    val sweepAngle = _sweepAngle.asStateFlow()

    private val _currentAngle = MutableStateFlow(0f)
    val currentAngle: StateFlow<Float> = _currentAngle.asStateFlow()

    private val _currentPitch = MutableStateFlow(0f)
    val currentPitch: StateFlow<Float> = _currentPitch.asStateFlow()

    private val _sweepDirection = MutableStateFlow(0)
    val sweepDirection: StateFlow<Int> = _sweepDirection.asStateFlow()

    private var nativeHandle: Long = 0L
    private val capturedFrames = mutableListOf<ByteArray>()
    private var accumulatedAngle = 0f
    private var accumulatedPitch = 0f
    private var accumulatedRoll = 0f
    private var lastTimestamp = 0L
    private var angularVelocity = 0f
    private var pitchVelocity = 0f

    /** True for a Gigapixel grid sweep (per-dot stills, perspective output). */
    private var gridMode = false

    /**
     * Guide-dot state machine: the dot layout for this sweep, when a dot may be
     * taken, and the single grid still allowed in flight. It is handed the
     * engine's frame hooks so dot state and frame buffers each keep one owner.
     */
    private val tracker = PanoramaDotTracker(
        captureFrame = { captureFrame() },
        registerStill = { jpeg, yaw, pitch, roll -> registerStill(jpeg, yaw, pitch, roll) },
        sweepActive = { _isSweeping.value },
        onSweepComplete = { sweepFinished() },
    )

    /** The dot stream the overlay renders. */
    val guideDots: StateFlow<List<GuideDot>> = tracker.guideDots

    /**
     * The Gigapixel grid's per-dot still source, wired by the camera owner.
     * @see PanoramaDotTracker.stillRequester
     */
    var stillRequester: ((yawDeg: Float, pitchDeg: Float, rollDeg: Float, onDone: (ByteArray?) -> Unit) -> Unit)?
        get() = tracker.stillRequester
        set(value) { tracker.stillRequester = value }

    /**
     * Latest analysis frame for panorama capture, with the sensor rotation (degrees) needed
     * to upright it. Delivered every frame by the analyzer; only the newest is kept — the
     * setter recycles any undelivered previous bitmap so a sweep doesn't leak one per frame.
     * All access is under [frameLock]: the analyzer writes on the main executor while
     * captureFrame() reads on the sensor thread, so an unsynchronized recycle would
     * use-after-free the bitmap mid-compress.
     */
    private val frameLock = Any()
    private var _latestFrame: Bitmap? = null
    private var _latestFrameRotation: Int = 0
    var latestFrame: Bitmap?
        get() = synchronized(frameLock) { _latestFrame }
        set(value) = synchronized(frameLock) {
            val old = _latestFrame
            _latestFrame = value
            if (old !== value && old != null && !old.isRecycled) {
                try { old.recycle() } catch (_: Exception) {}
            }
        }
    var latestFrameRotation: Int
        get() = synchronized(frameLock) { _latestFrameRotation }
        set(value) = synchronized(frameLock) { _latestFrameRotation = value }

    /** Atomically publishes one analyzer frame plus its rotation. */
    fun offerFrame(frame: Bitmap?, rotation: Int) = synchronized(frameLock) {
        val old = _latestFrame
        _latestFrame = frame
        _latestFrameRotation = rotation
        if (old !== frame && old != null && !old.isRecycled) {
            try { old.recycle() } catch (_: Exception) {}
        }
    }

    /** Atomically takes ownership of the pending frame (clearing the slot); caller must recycle. */
    fun takeFrame(): Pair<Bitmap?, Int> = synchronized(frameLock) {
        val f = _latestFrame
        val r = _latestFrameRotation
        _latestFrame = null
        f to r
    }

    /**
     * Invoked once when a sweep auto-completes (all guide dots captured, or a flat
     * panorama reaches its angular limit). The owner runs stitch + save.
     */
    var onSweepComplete: (() -> Unit)? = null

    /** Frame storage + native session constants; dot/angle policy lives in [PanoramaDotLayout]. */
    companion object {
        private const val FULL_CIRCLE_DEGREES_INT = 360

        // Frames are captured at full analysis resolution and stored
        // JPEG-compressed (decoded one at a time by the native stitcher).
        private const val JPEG_QUALITY = 92

        /** StitchNative projection ids: 0 = equirectangular ring, 1 = perspective grid. */
        private const val PROJECTION_EQUIRECT = 0
        private const val PROJECTION_PERSPECTIVE = 1
    }

    fun startSweep(grid: Boolean = false) {
        gridMode = grid
        accumulatedAngle = 0f
        accumulatedPitch = 0f
        accumulatedRoll = 0f
        lastTimestamp = 0L
        angularVelocity = 0f
        pitchVelocity = 0f
        _frameCount.value = 0
        _sweepAngle.value = 0f
        _sweepDirection.value = 0
        _currentAngle.value = 0f
        _currentPitch.value = 0f
        tracker.begin(grid)

        if (nativeHandle != 0L && StitchNative.isAvailable) StitchNative.free(nativeHandle)
        nativeHandle = if (StitchNative.isAvailable) {
            StitchNative.newSession(if (grid) PROJECTION_PERSPECTIVE else PROJECTION_EQUIRECT)
        } else {
            0L
        }
        capturedFrames.clear()

        // Seed a flat sweep with the starting frame, but only mark dot 0 captured if
        // a frame was actually available: the analyzer may not have delivered one
        // yet, and marking it captured with zero frames produced an empty sweep that
        // could never complete. A grid sweep takes stills per dot instead of sampling
        // the preview, so dot 0 stays CAPTURING — a "start here" hint that any
        // in-range dot can satisfy.
        if (!grid) {
            captureFrame()
            if (_frameCount.value > 0) {
                tracker.markCaptured(0)
            }
        }

        _isSweeping.value = true
        gyroscope?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }
    }

    fun stopSweep() {
        _isSweeping.value = false
        // A still still in flight is dropped by its own callback (the sweep is no
        // longer active); releasing here frees the next sweep's first dot.
        tracker.end()
        sensorManager.unregisterListener(this)
    }

    private fun captureFrame() {
        // Takes ownership of the pending analyzer frame (clearing the slot); the source bitmap
        // is always consumed here — either compressed to JPEG bytes or recycled on failure.
        val (frame, rotation) = takeFrame()
        if (frame == null) return
        try {
            if (frame.isRecycled || frame.width <= 0 || frame.height <= 0) return
            val handle = nativeHandle
            if (handle == 0L) return
            // Upright the sensor-oriented frame with the rotation the analyzer reported for it
            // (instead of the old hardcoded 90° that sideways-stitched landscape sensors), then
            // JPEG-compress for storage: frames are decoded on demand by the native stitcher,
            // one at a time, so a long high-resolution sweep stays memory-bounded.
            val rotated = uprightFrame(frame, rotation) ?: return
            val jpeg = compressFrame(frame, rotated) ?: return
            // Keep the same JPEG bytes the native registrar receives, so the GPU
            // compositor can decode kept frames into textures by capture index.
            capturedFrames.add(jpeg)
            StitchNative.addFrame(handle, jpeg, accumulatedAngle, accumulatedPitch, accumulatedRoll)
            _frameCount.value = _frameCount.value + 1
        } finally {
            // The analyzer hands off ownership; either the rotated copy above survives as JPEG
            // bytes or nothing does — the source bitmap is always consumed here.
            try { frame.recycle() } catch (_: Exception) {}
        }
    }

    /** Rotates the sensor-oriented frame upright; null when rotation fails. */
    private fun uprightFrame(frame: Bitmap, rotation: Int): Bitmap? {
        val normalized = ((rotation % FULL_CIRCLE_DEGREES_INT) + FULL_CIRCLE_DEGREES_INT) %
            FULL_CIRCLE_DEGREES_INT
        if (normalized == 0) return frame
        val rotMatrix = Matrix().apply { postRotate(normalized.toFloat()) }
        return try {
            Bitmap.createBitmap(frame, 0, 0, frame.width, frame.height, rotMatrix, true)
        } catch (_: Exception) {
            null
        }
    }

    /** JPEG-compresses the upright frame; null when compression fails or is empty. */
    private fun compressFrame(frame: Bitmap, rotated: Bitmap): ByteArray? {
        val baos = ByteArrayOutputStream()
        val ok = try {
            rotated.compress(Bitmap.CompressFormat.JPEG, JPEG_QUALITY, baos)
        } catch (_: Exception) {
            false
        }
        if (rotated !== frame) {
            try { rotated.recycle() } catch (_: Exception) {}
        }
        if (!ok) return null
        val jpeg = baos.toByteArray()
        if (jpeg.isEmpty()) return null
        return jpeg
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (!_isSweeping.value) return
        if (event.sensor.type != Sensor.TYPE_GYROSCOPE) return

        val timestamp = event.timestamp
        if (lastTimestamp != 0L) {
            val dt = (timestamp - lastTimestamp) / 1_000_000_000f
            val pitchRate = Math.toDegrees(event.values[0].toDouble()).toFloat()
            val yawRate = -Math.toDegrees(event.values[1].toDouble()).toFloat()
            val rollRate = Math.toDegrees(event.values[2].toDouble()).toFloat()
            pitchVelocity = pitchRate
            angularVelocity = yawRate
            accumulatedPitch += pitchRate * dt
            accumulatedAngle += yawRate * dt
            accumulatedRoll += rollRate * dt
            _currentPitch.value = accumulatedPitch
            _currentAngle.value = accumulatedAngle
            _sweepAngle.value = Math.abs(accumulatedAngle)

            // Mirror the dot ring to match the sweep direction (flat pano only: a
            // grid's dots are two-sided around the centre, so mirroring gains nothing).
            val turned = Math.abs(accumulatedAngle) > PanoramaDotLayout.SWEEP_DIRECTION_MIN_ANGLE
            if (_sweepDirection.value == 0 && turned) {
                val dir = if (accumulatedAngle > 0) 1 else -1
                _sweepDirection.value = dir
                if (dir == -1 && !gridMode) tracker.mirrorAngles()
            }

            tracker.tick(
                accumulatedAngle, accumulatedPitch, accumulatedRoll,
                angularVelocity, pitchVelocity,
            )
        }
        lastTimestamp = timestamp

        // A grid sweep can also finish from the last still's callback (its final
        // dot resolves off the sensor thread), so the tracker owns the latch.
        val overrun = !gridMode && Math.abs(accumulatedAngle) > PanoramaDotLayout.PANO_MAX_ANGLE
        tracker.finishIfComplete(force = overrun)
    }

    /** The tracker's completion hook: stop listening, then let the owner stitch. */
    private fun sweepFinished() {
        stopSweep()
        onSweepComplete?.invoke()
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}

    /** Appends an already-upright grid still and registers its pose with the stitcher. */
    private fun registerStill(jpeg: ByteArray, yaw: Float, pitch: Float, roll: Float) {
        capturedFrames.add(jpeg)
        val handle = nativeHandle
        if (handle != 0L && StitchNative.isAvailable) StitchNative.addFrame(handle, jpeg, yaw, pitch, roll)
        _frameCount.value = _frameCount.value + 1
    }

    /**
     * Produces the stitched panorama. Tries the GPU compositor first (Rust
     * registration → [GpuStitcher] warp+blend), falling back to the full Rust
     * CPU stitcher if registration, EGL/GLES, or GPU compositing fails. Returns
     * the JPEG bytes plus GPano geometry, or null.
     */
    suspend fun stitch(): Pair<ByteArray, PanoInfo>? {
        val handle = nativeHandle
        if (handle == 0L || _frameCount.value < 2) {
            Log.status("PanoramaEngine", "stitch skipped: handle=$handle frames=${_frameCount.value}")
            return null
        }
        _isStitching.value = true
        return withContext(Dispatchers.IO) {
            try {
                Log.status("PanoramaEngine", "stitch start: frames=${_frameCount.value} grid=$gridMode")
                val gpu = gpuStitch(handle)
                if (gpu != null) {
                    gpu
                } else {
                    Log.status("PanoramaEngine", "GPU path failed; falling back to CPU stitch")
                    cpuStitch(handle)
                }
            } catch (e: IllegalStateException) {
                Log.error("PanoramaEngine", "GPU stitch threw; falling back to CPU", e)
                try {
                    cpuStitch(handle)
                } catch (e2: IllegalStateException) {
                    Log.error("PanoramaEngine", "CPU stitch also failed", e2)
                    null
                } catch (e2: IllegalArgumentException) {
                    Log.error("PanoramaEngine", "CPU stitch also failed", e2)
                    null
                }
            } catch (e: IllegalArgumentException) {
                Log.error("PanoramaEngine", "GPU stitch threw; falling back to CPU", e)
                try {
                    cpuStitch(handle)
                } catch (e2: IllegalStateException) {
                    Log.error("PanoramaEngine", "CPU stitch also failed", e2)
                    null
                } catch (e2: IllegalArgumentException) {
                    Log.error("PanoramaEngine", "CPU stitch also failed", e2)
                    null
                }
            } finally {
                _isStitching.value = false
            }
        }
    }

    /** GPU path: Rust registration blob → [GpuStitcher] → JPEG. Null on any failure. */
    private fun gpuStitch(handle: Long): Pair<ByteArray, PanoInfo>? {
        val t0 = System.currentTimeMillis()
        val blob = StitchNative.estimate(handle)
        if (blob == null) {
            Log.status("PanoramaEngine", "estimate returned null (registration failed)")
            return null
        }
        val estimate = GpuStitcher.parseEstimate(blob)
        if (estimate == null) {
            Log.status("PanoramaEngine", "parseEstimate returned null (bad blob, ${blob.size} bytes)")
            return null
        }
        val tReg = System.currentTimeMillis()
        Log.status(
            "PanoramaEngine",
            "estimate ok in ${tReg - t0}ms: " +
                "canvas=${estimate.canvasW}x${estimate.canvasH} " +
                "cams=${estimate.cams.size} frames=${capturedFrames.size}"
        )
        val result = GpuStitcher.composite(estimate, capturedFrames, perspective = gridMode)
        if (result == null) {
            Log.status("PanoramaEngine", "GpuStitcher.composite returned null")
            return null
        }
        val tComp = System.currentTimeMillis()
        val output = finishComposite(result) ?: return null
        Log.status(
            "PanoramaEngine",
            "GPU stitch: estimate=${tReg - t0}ms composite=${System.currentTimeMillis() - tComp}ms -> " +
                "${output.second.croppedWidth}x${output.second.croppedHeight}"
        )
        return output
    }

    /**
     * Turns a composited canvas into saved JPEG bytes plus geometry. The grid
     * canvas already sits at the sensor's native ratio, but cropping to the largest
     * opaque content rect breaks that ratio and leaves the cut edges ragged, so a
     * centered native-ratio rect is re-inscribed inside the *content* — cropping
     * before the content rect would simply put the transparent margins back. The
     * ratio's orientation comes from the canvas the stitcher chose rather than from
     * the content rect, so the GPU and CPU paths frame the photo the same way even
     * when a few grid corners came out empty. Consumes [result]'s bitmap.
     */
    private fun finishComposite(result: GpuStitcher.CompositeResult): Pair<ByteArray, PanoInfo>? {
        var bitmap = result.bitmap
        var cropLeft = result.croppedLeft
        var cropTop = result.croppedTop
        try {
            if (gridMode) {
                val base = if (result.fullWidth >= result.fullHeight) {
                    PanoramaDotLayout.ASPECT_RATIO_4_3
                } else {
                    1.0 / PanoramaDotLayout.ASPECT_RATIO_4_3
                }
                val (ratioW, ratioH) = PanoramaDotLayout.inscribeAspect(bitmap.width, bitmap.height, base)
                if (ratioW != bitmap.width || ratioH != bitmap.height) {
                    val dx = (bitmap.width - ratioW) / 2
                    val dy = (bitmap.height - ratioH) / 2
                    val trimmed = Bitmap.createBitmap(bitmap, dx, dy, ratioW, ratioH)
                    if (trimmed !== bitmap) {
                        bitmap.recycle()
                        bitmap = trimmed
                    }
                    cropLeft += dx
                    cropTop += dy
                }
            }
            val baos = ByteArrayOutputStream()
            if (!bitmap.compress(Bitmap.CompressFormat.JPEG, JPEG_QUALITY, baos)) return null
            val cw = bitmap.width
            val ch = bitmap.height
            if (cw <= 0 || ch <= 0 || baos.size() == 0) return null
            val info = PanoInfo(
                projectionType = if (gridMode) "perspective" else "cylindrical",
                fullWidth = result.fullWidth,
                fullHeight = result.fullHeight,
                croppedWidth = cw,
                croppedHeight = ch,
                croppedLeft = cropLeft,
                croppedTop = cropTop,
            )
            return Pair(baos.toByteArray(), info)
        } finally {
            runCatching { bitmap.recycle() }
        }
    }

    /** CPU fallback: the full Rust stitcher. */
    private fun cpuStitch(handle: Long): Pair<ByteArray, PanoInfo>? {
        val t0 = System.currentTimeMillis()
        val jpeg = StitchNative.stitch(handle)
        if (jpeg == null) {
            Log.error("PanoramaEngine", "CPU stitch returned null (registration/stitch failed)")
            return null
        }
        val opts = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size, opts)
        val w = opts.outWidth
        val h = opts.outHeight
        if (w <= 0 || h <= 0) return null
        Log.status("PanoramaEngine", "CPU stitch ok in ${System.currentTimeMillis() - t0}ms -> ${w}x$h")
        val info = PanoInfo(
            projectionType = if (gridMode) "perspective" else "cylindrical",
            fullWidth = w,
            fullHeight = h,
            croppedWidth = w,
            croppedHeight = h,
            croppedLeft = 0,
            croppedTop = 0,
        )
        return Pair(jpeg, info)
    }

    fun saveToMediaStore(
        jpeg: ByteArray,
        info: PanoInfo,
        saveTarget: SaveTarget = SaveTarget.MediaStoreDefault,
    ): android.net.Uri? {
        // A Gigapixel grid is a rectilinear photo, not a panorama: GPano XMP would
        // make viewers bend it like a 360 image, so it is written raw.
        val prefix = if (gridMode) "GIGA" else "PANO"
        val name = "${prefix}_${MediaStoreSaver.timestamp()}.jpg"
        val tagged = if (gridMode) jpeg else PanoXmp.injectXmp(jpeg, PanoXmp.buildGPanoXmp(info))
        val treeUri = (saveTarget as? SaveTarget.SafTree)?.treeUri
        if (treeUri != null) {
            val doc = SafDocuments.createImageDoc(context.contentResolver, treeUri, name)
            if (doc != null) {
                MediaStoreSaver.saveJpegBytesToUri(context.contentResolver, doc, tagged)?.let { uri ->
                    Log.status("PanoramaEngine", "Saved $prefix to $uri ${tagged.size} bytes")
                    return uri
                }
                Log.status("PanoramaEngine", "SAF save failed for $prefix; using MediaStore")
            }
        }
        val contentValues = MediaStoreSaver.imageValues(name)
        return MediaStoreSaver.saveJpegBytes(context.contentResolver, contentValues, tagged).also { uri ->
            if (uri == null) {
                Log.error("PanoramaEngine", "MediaStore save failed for $prefix")
            } else {
                Log.status("PanoramaEngine", "Saved $prefix to $uri ${tagged.size} bytes")
            }
        }
    }

    fun reset() {
        tracker.reset()
        tracker.withLock {
            // On the tracker's lock on purpose: a grid still that is finishing right
            // now registers its frame with the native handle, so the handle must not
            // be freed while that callback runs.
            if (nativeHandle != 0L && StitchNative.isAvailable) StitchNative.free(nativeHandle)
            nativeHandle = 0L
            capturedFrames.clear()
            _frameCount.value = 0
            _sweepAngle.value = 0f
            _isSweeping.value = false
            _isStitching.value = false
            _currentAngle.value = 0f
            _currentPitch.value = 0f
            _sweepDirection.value = 0
            accumulatedPitch = 0f
            accumulatedRoll = 0f
            pitchVelocity = 0f
        }
        // takeFrame() takes ownership; recycle whatever the analyzer left pending.
        val (pending, _) = takeFrame()
        if (pending != null && !pending.isRecycled) {
            try { pending.recycle() } catch (_: Exception) {}
        }
    }
}
