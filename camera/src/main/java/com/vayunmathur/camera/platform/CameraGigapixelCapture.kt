package com.vayunmathur.camera.platform

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Matrix
import com.vayunmathur.camera.platform.camera2.CapturedStill
import com.vayunmathur.camera.platform.camera2.Camera2Session
import com.vayunmathur.library.log.Log
import java.io.ByteArrayOutputStream

/**
 * Still source for the Gigapixel grid ([PanoramaEngine] with `grid = true`).
 *
 * A grid dot needs a full-resolution frame, not the ~1080p analysis image the
 * flat panorama sweeps on, so the engine asks for one still per aligned dot
 * through [PanoramaEngine.stillRequester]. This file is the Camera2 side of that
 * contract: one plain still capture per request, uprighted into display space.
 */

/** Normalizing modulus for degrees. */
private const val FULL_CIRCLE = 360

/**
 * Quality for the uprighted still: one notch above the stitcher's own 92, so the
 * extra generation this rotation costs stays below the output's own quantization.
 */
private const val STILL_REENCODE_QUALITY = 95

/** Log tag for grid capture diagnostics. */
private const val TAG = "Gigapixel"

/**
 * Points the panorama engine's per-dot still requests at the live Camera2
 * session. Called before [PanoramaEngine.startSweep] with `grid = true`; the
 * flat ring never reads it, and a sweep without a session reports a failed dot
 * so the user can simply align and try again.
 */
internal fun CameraViewModel.installGigapixelStillSource() {
    panoramaEngine.stillRequester = { _, _, _, onDone -> requestGigapixelStill(onDone) }
}

/**
 * Requests exactly one grid still. The engine serializes requests (one in flight
 * at a time), which also matches the session's single-pending-still rule, so a
 * busy session fails fast instead of queueing behind the sweep.
 */
private fun CameraViewModel.requestGigapixelStill(onDone: (ByteArray?) -> Unit) {
    val session = activeCamera2Session
    if (session == null) {
        Log.error(TAG, "No Camera2 session live; grid still skipped")
        onDone(null)
        return
    }
    session.capture(
        callback = object : Camera2Session.StillCallback {
            override fun onStillCaptured(still: CapturedStill) {
                onDone(uprightStillToJpeg(still))
            }

            override fun onStillFailed(message: String) {
                Log.error(TAG, "Grid still capture failed: $message")
                onDone(null)
            }
        },
        // The session's own display rotation, no mirroring and no Ultra HDR:
        // mirrored pixels would disagree with the unmirrored gyro angles the
        // frames are registered with, and a gain-mapped JPEG_R payload buys
        // nothing for a frame that is only ever decoded as a base image.
        displayRotationDegrees = null,
        mirrored = false,
        ultraHdrRequested = false,
    )
}

/**
 * The bytes the stitcher wants: an upright plain JPEG. The HAL encodes
 * sensor-oriented pixels and carries the uprighting as EXIF metadata only, which
 * the native decoder ignores — so a nonzero rotation is applied to the pixels
 * here. An already-upright frame (landscape back-lens) is passed through
 * untouched, without a decode. Null on any failure; the engine then frees the
 * dot for another attempt rather than registering a sideways frame.
 */
internal fun uprightStillToJpeg(still: CapturedStill): ByteArray? {
    val rotation = ((still.metadata.rotationDegrees % FULL_CIRCLE) + FULL_CIRCLE) % FULL_CIRCLE
    if (rotation == 0) return still.jpegBytes
    val bytes = still.jpegBytes
    val decoded = runCatching { BitmapFactory.decodeByteArray(bytes, 0, bytes.size) }.getOrNull()
        ?: return null
    val rotated = runCatching {
        Bitmap.createBitmap(
            decoded, 0, 0, decoded.width, decoded.height,
            Matrix().apply { postRotate(rotation.toFloat()) }, true,
        )
    }.getOrElse {
        decoded.recycle()
        Log.error(TAG, "Could not rotate grid still by $rotation°")
        return null
    }
    try {
        val out = ByteArrayOutputStream()
        val ok = runCatching { rotated.compress(Bitmap.CompressFormat.JPEG, STILL_REENCODE_QUALITY, out) }
            .getOrDefault(false)
        return if (ok && out.size() > 0) out.toByteArray() else null
    } finally {
        if (rotated !== decoded) runCatching { rotated.recycle() }
        runCatching { decoded.recycle() }
    }
}
