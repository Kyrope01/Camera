package com.vayunmathur.camera.platform

import kotlin.math.abs

/** Alignment state of one panorama guide dot. */
enum class GuideDotState {
    PENDING,
    ALIGNING,
    CAPTURING,
    CAPTURED
}

/** A panorama sweep target at a given angle and pitch. */
data class GuideDot(
    val index: Int,
    val targetAngle: Float,
    val targetPitch: Float = 0f,
    val state: GuideDotState
)

/**
 * Guide-dot layouts and the angular windows a sweep uses to decide when a frame
 * may be taken. Angles are sweep-relative: yaw is the accumulated sweep angle,
 * pitch the accumulated tilt, both in degrees, so a layout is independent of
 * where the user started pointing.
 *
 *  - [ring] — the flat panorama: 12 dots spaced 30° in yaw on one level row,
 *    stitched equirectangularly into a band;
 *  - [grid] — the Gigapixel capture: a 4×3 grid of full-resolution stills,
 *    stitched rectilinearly into one very high resolution photo.
 */
internal object PanoramaDotLayout {

    /** Flat panorama: dots per revolution and their angular spacing. */
    const val RING_DOT_COUNT = 12
    const val RING_YAW_STEP_DEGREES = 30f

    /**
     * Gigapixel grid columns and rows. The 12° column / 15° row spacing keeps
     * roughly a third of a frame overlapping each neighbour, is wide enough that
     * two dots can never share the 3° capture window (so "the nearest aligned
     * dot" is unambiguous), and stays under the stitcher's 55° match gate for
     * every neighbour pair — which keeps the registration graph connected
     * without sweeping the camera all the way around.
     */
    val GRID_YAW_DEGREES = floatArrayOf(-18f, -6f, 6f, 18f)
    val GRID_PITCH_DEGREES = floatArrayOf(0f, 15f, -15f)

    /** A frame is taken when the reticle is within this of a dot and steady. */
    const val ALIGNMENT_THRESHOLD_DEGREES = 3f
    const val PITCH_THRESHOLD_DEGREES = 5f
    /** Double the capture window still shows the dot as "aligning". */
    const val ALIGNMENT_WINDOW_MULTIPLIER = 2f

    /** Slew-rate ceiling for taking a frame, in degrees/second. */
    const val MAX_VELOCITY_DPS = 30f

    /**
     * A grid dot costs a full-resolution still plus a visible shutter hold, so it
     * asks for a steadier hand than a continuous flat sweep; 12°/s is still well
     * above what a held phone drifts at.
     */
    const val GRID_MAX_VELOCITY_DPS = 12f

    /** Sweep direction locks in once the user has moved this far. */
    const val SWEEP_DIRECTION_MIN_ANGLE = 10f
    const val HALF_CIRCLE_DEGREES = 180f
    const val FULL_CIRCLE_DEGREES = 360f

    /** Safety auto-finish once a flat panorama has swept a full circle (+ margin). */
    const val PANO_MAX_ANGLE = 380f

    /** Sensor-native ratio of a rectilinear (Gigapixel) output. */
    const val ASPECT_RATIO_4_3 = 4.0 / 3.0

    /** Ratio slack below which a crop would remove no pixels, only rounding. */
    private const val ASPECT_TOLERANCE = 1e-3

    /** Flat ring: dot 0 starts CAPTURING as the "start here" hint. */
    fun ring(): List<GuideDot> = (0 until RING_DOT_COUNT).map { i ->
        GuideDot(
            index = i,
            targetAngle = i * RING_YAW_STEP_DEGREES,
            targetPitch = 0f,
            state = if (i == 0) GuideDotState.CAPTURING else GuideDotState.PENDING,
        )
    }

    /**
     * Gigapixel grid: 4 yaw columns × 3 pitch rows, walked in snake order
     * (left→right, then right→left) so consecutive targets stay adjacent and the
     * user never crosses the whole grid between two shots. Rows run level, up,
     * down: holding the horizon first keeps the sweep steady.
     */
    fun grid(): List<GuideDot> {
        val dots = ArrayList<GuideDot>(GRID_YAW_DEGREES.size * GRID_PITCH_DEGREES.size)
        GRID_PITCH_DEGREES.forEachIndexed { row, pitch ->
            val yaws = if (row % 2 == 0) GRID_YAW_DEGREES.toList() else GRID_YAW_DEGREES.reversed()
            for (yaw in yaws) {
                val index = dots.size
                dots.add(
                    GuideDot(
                        index = index,
                        targetAngle = yaw,
                        targetPitch = pitch,
                        state = if (index == 0) GuideDotState.CAPTURING else GuideDotState.PENDING,
                    )
                )
            }
        }
        return dots
    }

    /** Smallest signed difference of an angle in degrees, normalized to (-180, 180]. */
    fun wrapDegrees(deg: Float): Float {
        var d = deg % FULL_CIRCLE_DEGREES
        if (d > HALF_CIRCLE_DEGREES) d -= FULL_CIRCLE_DEGREES
        if (d < -HALF_CIRCLE_DEGREES) d += FULL_CIRCLE_DEGREES
        return d
    }

    /**
     * Largest rectangle of aspect ratio `target` (= width / height) that fits a
     * width×height image; the caller centers it. Already-correct input comes back
     * unchanged. The Rust stitcher applies the same rule to its CPU canvas, so
     * both output paths frame the photo identically.
     */
    fun inscribeAspect(width: Int, height: Int, target: Double): Pair<Int, Int> {
        if (width <= 0 || height <= 0 || target <= 0.0) return width to height
        val aspect = width.toDouble() / height
        if (abs(aspect - target) < ASPECT_TOLERANCE) return width to height
        return if (aspect > target) {
            (height * target).toInt().coerceIn(1, width) to height
        } else {
            width to (width / target).toInt().coerceIn(1, height)
        }
    }
}
