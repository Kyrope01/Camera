package com.vayunmathur.camera.platform

import com.vayunmathur.library.log.Log
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.abs

/**
 * Guide-dot state machine for a panorama sweep: which dot the reticle is on, when
 * it may be taken, and — for a Gigapixel grid — the single full-resolution still
 * request that is allowed in flight.
 *
 * The tracker owns dot state only. Taking a frame stays with the owner, through
 * [captureFrame] (a flat ring's pending analysis frame) and [registerStill] (a
 * grid still, delivered with the angles it was shot at), so the sweep's frame
 * buffers, native session and progress counters keep exactly one owner.
 *
 * Every transition runs under [lock]: the sensor thread drives [tick] while the
 * camera executor delivers still results, and a `StateFlow` update is not atomic
 * — an unsynchronized pair could revert a CAPTURED dot and shoot that dot twice.
 */
internal class PanoramaDotTracker(
    private val captureFrame: () -> Unit,
    private val registerStill: (jpeg: ByteArray, yaw: Float, pitch: Float, roll: Float) -> Unit,
    private val sweepActive: () -> Boolean,
    private val onSweepComplete: () -> Unit,
) {

    /**
     * Per-dot still source for a Gigapixel grid, wired by the camera owner. Called
     * with the sweep angles sampled when the shutter was pressed; `onDone` takes
     * the upright JPEG bytes, or null when the capture failed, and may be invoked
     * on the camera's own executor. A flat ring never reads it.
     */
    var stillRequester: ((yawDeg: Float, pitchDeg: Float, rollDeg: Float, onDone: (ByteArray?) -> Unit) -> Unit)? = null

    private val lock = Any()
    private val _guideDots = MutableStateFlow<List<GuideDot>>(emptyList())
    val guideDots: StateFlow<List<GuideDot>> = _guideDots.asStateFlow()

    private var gridMode = false
    private var stillInFlight = false
    private var finishSignalled = false

    // The still request reserved by the current tick and fired once its dot states
    // commit. Sensor-thread-only, so it needs no lock; a negative dot is "none".
    private var pendingStillDot = -1
    private var pendingYaw = 0f
    private var pendingPitch = 0f
    private var pendingRoll = 0f
    private var pendingStillGeneration = -1L

    /**
     * Incremented by every [begin]: a still callback carries the generation it was
     * requested under, so bytes from a sweep that has already ended (or been
     * restarted) cannot register into this one or close a dot of it.
     */
    private var generation = 0L

    /** Lays out [PanoramaDotLayout.grid] or [PanoramaDotLayout.ring] for a new sweep. */
    fun begin(grid: Boolean) {
        synchronized(lock) {
            generation += 1
            gridMode = grid
            stillInFlight = false
            finishSignalled = false
            pendingStillDot = -1
            _guideDots.value = if (grid) PanoramaDotLayout.grid() else PanoramaDotLayout.ring()
        }
    }

    /** The sweep ended: release the still slot so the next one starts clean. */
    fun end() {
        synchronized(lock) {
            stillInFlight = false
            pendingStillDot = -1
        }
    }

    /** Session teardown: forget the dots as well as the in-flight state. */
    fun reset() {
        synchronized(lock) {
            _guideDots.value = emptyList()
            end()
            finishSignalled = false
        }
    }

    /**
     * Runs [block] while holding the tracker's lock. The engine uses it to release
     * its native session without racing a grid still that is registering a frame
     * with that very handle — dot state and the handle share one critical section.
     */
    fun <R> withLock(block: () -> R): R = synchronized(lock) { block() }

    /** Closes one dot out of band — the flat sweep's seeded first frame. */
    fun markCaptured(index: Int) = updateState(index, GuideDotState.CAPTURED)

    /** Mirrors every ring target to follow a reversed sweep (flat layouts only). */
    fun mirrorAngles() {
        synchronized(lock) {
            _guideDots.value = _guideDots.value.map { it.copy(targetAngle = -it.targetAngle) }
        }
    }

    /**
     * One gyro sample, in sweep-relative degrees and degrees/second. Captures into
     * at most one dot: the pending analysis frame for a ring, a full-resolution
     * still request for a grid (whose dot stays CAPTURING until the bytes land).
     */
    fun tick(yaw: Float, pitch: Float, roll: Float, yawVelocity: Float, pitchVelocity: Float) {
        val sample = SweepSample(yaw, pitch, roll, yawVelocity, pitchVelocity)
        synchronized(lock) { tickLocked(sample) }
        firePendingStill()
    }

    /**
     * Ends the sweep once every dot is captured, or when [force] (a flat panorama
     * overrun) says so. Completion can be observed from the sensor thread *and*
     * from the last grid still's callback, so it is signalled once per sweep.
     */
    fun finishIfComplete(force: Boolean) {
        val finish = synchronized(lock) {
            val dots = _guideDots.value
            val allCaptured = dots.isNotEmpty() && dots.all { it.state == GuideDotState.CAPTURED }
            if (!finishSignalled && (allCaptured || force)) {
                finishSignalled = true
                true
            } else {
                false
            }
        }
        if (finish) onSweepComplete()
    }

    /** [tick]'s state update; the caller holds [lock]. */
    private fun tickLocked(sample: SweepSample) {
        val velocityLimit = velocityLimit()
        // One capture per tick; a grid also allows exactly one still in flight.
        var busy = gridMode && stillInFlight
        _guideDots.value = _guideDots.value.map { dot ->
            val (updated, consumed) = alignDot(dot, sample, velocityLimit, !busy)
            if (consumed) busy = true
            updated
        }
    }

    /**
     * Resolve one dot for this tick. A dot the reticle is inside, with the sweep
     * steady and the tick's capture slot free, is taken; every other case only
     * reports how close the user is, so the overlay can guide them in.
     */
    private fun alignDot(
        dot: GuideDot,
        sample: SweepSample,
        velocityLimit: Float,
        slotFree: Boolean,
    ): Pair<GuideDot, Boolean> {
        if (dot.state == GuideDotState.CAPTURED) return dot to false
        val angleDiff = abs(PanoramaDotLayout.wrapDegrees(sample.yaw - dot.targetAngle))
        val pitchDiff = abs(sample.pitch - dot.targetPitch)
        val withinCapture =
            angleDiff < PanoramaDotLayout.ALIGNMENT_THRESHOLD_DEGREES &&
                pitchDiff < PanoramaDotLayout.PITCH_THRESHOLD_DEGREES
        if (!withinCapture) return hint(dot, angleDiff, pitchDiff) to false
        val steady = abs(sample.yawVelocity) < velocityLimit && abs(sample.pitchVelocity) < velocityLimit
        if (!steady || !slotFree) return dot.copy(state = GuideDotState.CAPTURING) to false
        return if (gridMode) {
            reserveStill(dot, sample) to true
        } else {
            captureFrame()
            dot.copy(state = GuideDotState.CAPTURED) to true
        }
    }

    /** The dot's non-capturing state: closer than the capture window means "aligning". */
    private fun hint(dot: GuideDot, angleDiff: Float, pitchDiff: Float): GuideDot {
        val window = PanoramaDotLayout.ALIGNMENT_THRESHOLD_DEGREES * PanoramaDotLayout.ALIGNMENT_WINDOW_MULTIPLIER
        val pitchWindow = PanoramaDotLayout.PITCH_THRESHOLD_DEGREES * PanoramaDotLayout.ALIGNMENT_WINDOW_MULTIPLIER
        return when {
            angleDiff < window && pitchDiff < pitchWindow -> dot.copy(state = GuideDotState.ALIGNING)
            dot.state == GuideDotState.PENDING -> dot
            else -> dot.copy(state = GuideDotState.PENDING)
        }
    }

    /**
     * Reserves the sweep's one in-flight still slot for [dot] and records the
     * angles to register it with. The request itself goes out from
     * [firePendingStill], *after* this tick's dot states are committed: a callback
     * that lands synchronously (a session-less failure) must not write dot state
     * while that map is still in flight and revert its own capture.
     */
    private fun reserveStill(dot: GuideDot, sample: SweepSample): GuideDot {
        pendingStillDot = dot.index
        pendingYaw = sample.yaw
        pendingPitch = sample.pitch
        pendingRoll = sample.roll
        pendingStillGeneration = generation
        stillInFlight = true
        return dot.copy(state = GuideDotState.CAPTURING)
    }

    /** Issues the reserved still request, or falls back to an analysis frame. */
    private fun firePendingStill() {
        val dotIndex = pendingStillDot
        if (dotIndex < 0) return
        pendingStillDot = -1
        val request = stillRequester
        if (request == null) {
            // No still source wired (no live session): take the pending analysis
            // frame instead, so a preview-only sweep completes rather than
            // hanging on the first dot.
            synchronized(lock) {
                stillInFlight = false
                captureFrame()
                updateState(dotIndex, GuideDotState.CAPTURED)
            }
            return
        }
        val yaw = pendingYaw
        val pitch = pendingPitch
        val roll = pendingRoll
        val gen = pendingStillGeneration
        val sent = runCatching {
            request(yaw, pitch, roll) { jpeg -> onStill(dotIndex, gen, yaw, pitch, roll, jpeg) }
        }.onFailure { Log.error(TAG, "Still request for dot $dotIndex failed", it) }.isSuccess
        if (!sent) synchronized(lock) { stillInFlight = false }
    }

    /**
     * Grid still completion, on the camera executor: register the bytes and close
     * the dot, or free it for another try. A still that arrives after the sweep
     * stopped is dropped — its pose no longer belongs to this session.
     */
    private fun onStill(
        index: Int,
        generationAtRequest: Long,
        yaw: Float,
        pitch: Float,
        roll: Float,
        jpeg: ByteArray?,
    ) {
        synchronized(lock) {
            if (generationAtRequest != generation) {
                // The sweep was restarted after this request went out: the pose is
                // stale and this is not the dot that slot refers to, so drop it and
                // leave the current sweep's in-flight flag alone.
                Log.debug(TAG, "Dropping still from a finished sweep (dot $index)")
                return
            }
            stillInFlight = false
            if (!sweepActive()) return
            if (jpeg == null || jpeg.isEmpty()) {
                updateState(index, GuideDotState.PENDING)
                return
            }
            registerStill(jpeg, yaw, pitch, roll)
            updateState(index, GuideDotState.CAPTURED)
        }
        finishIfComplete(force = false)
    }

    private fun updateState(index: Int, state: GuideDotState) {
        synchronized(lock) {
            _guideDots.value = _guideDots.value.map {
                if (it.index == index && it.state != GuideDotState.CAPTURED) it.copy(state = state) else it
            }
        }
    }

    private fun velocityLimit(): Float =
        if (gridMode) PanoramaDotLayout.GRID_MAX_VELOCITY_DPS else PanoramaDotLayout.MAX_VELOCITY_DPS

    /** One gyro sample: sweep-relative angles (degrees) and slew rates (degrees/second). */
    private data class SweepSample(
        val yaw: Float,
        val pitch: Float,
        val roll: Float,
        val yawVelocity: Float,
        val pitchVelocity: Float,
    )

    private companion object {
        private const val TAG = "PanoramaDots"
    }
}
