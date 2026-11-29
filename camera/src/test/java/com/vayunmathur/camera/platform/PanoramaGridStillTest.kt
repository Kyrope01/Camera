package com.vayunmathur.camera.platform

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Color
import android.hardware.Sensor
import android.hardware.SensorEvent
import androidx.test.core.app.ApplicationProvider
import com.vayunmathur.camera.platform.camera2.CapturedStill
import com.vayunmathur.camera.platform.camera2.StillCaptureMetadata
import java.io.ByteArrayOutputStream
import java.lang.reflect.Constructor
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertSame
import kotlin.test.assertTrue
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * Gigapixel grid capture: the per-dot still request path through
 * [PanoramaDotTracker], and the uprighting a HAL still needs before the
 * stitcher can register it against the sweep angles.
 */
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class PanoramaGridStillTest {

    private val context = ApplicationProvider.getApplicationContext<android.content.Context>()

    private fun jpeg(w: Int = 24, h: Int = 16): ByteArray {
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888).apply { eraseColor(Color.GREEN) }
        val out = ByteArrayOutputStream()
        bmp.compress(Bitmap.CompressFormat.JPEG, 95, out)
        bmp.recycle()
        return out.toByteArray()
    }

    private fun gyroSensor(): Sensor {
        // Robolectric has no default gyro; allocate a Sensor and set its type.
        val unsafeClass = Class.forName("sun.misc.Unsafe")
        val theUnsafe = unsafeClass.getDeclaredField("theUnsafe").apply { isAccessible = true }.get(null)
        val allocate = unsafeClass.getMethod("allocateInstance", Class::class.java)
        val sensor = allocate.invoke(theUnsafe, Sensor::class.java) as Sensor
        for (name in listOf("mType", "type")) {
            try {
                val field = Sensor::class.java.getDeclaredField(name)
                field.isAccessible = true
                field.setInt(sensor, Sensor.TYPE_GYROSCOPE)
                return sensor
            } catch (_: Exception) {
            }
        }
        return sensor
    }

    private fun gyroEvent(timestampNs: Long, x: Float, y: Float, z: Float): SensorEvent {
        val ctor: Constructor<SensorEvent> =
            SensorEvent::class.java.getDeclaredConstructor(Int::class.javaPrimitiveType)
        ctor.isAccessible = true
        val event = ctor.newInstance(3)
        event.values[0] = x
        event.values[1] = y
        event.values[2] = z
        val tsField = SensorEvent::class.java.getDeclaredField("timestamp")
        tsField.isAccessible = true
        tsField.setLong(event, timestampNs)
        val sensorField = SensorEvent::class.java.getDeclaredField("sensor")
        sensorField.isAccessible = true
        sensorField.set(event, gyroSensor())
        return event
    }

    /**
     * One gyro sample turning the device [degreesPerSecond] in yaw for a second.
     * The engine integrates `yawRate = -toDegrees(values[1])` (PanoramaEngine.onSensorChanged),
     * so a rate of +N°/s about the y axis drives the sweep toward *negative* yaw —
     * the sign the dot-0 comment below relies on.
     */
    private fun yawAtRate(engine: PanoramaEngine, tsNs: Long, degreesPerSecond: Float) {
        val radPerSec = Math.toRadians(degreesPerSecond.toDouble()).toFloat()
        engine.onSensorChanged(gyroEvent(tsNs, 0f, radPerSec, 0f))
    }

    @Test fun alignedGridDotRequestsOneStillAndClosesTheDot() {
        val engine = PanoramaEngine(context)
        val bytes = jpeg()
        var requests = 0
        val sampled = mutableListOf<Float>()
        engine.stillRequester = { yaw, pitch, roll, onDone ->
            requests++
            sampled += listOf(yaw, pitch, roll)
            onDone(bytes)
        }
        engine.startSweep(grid = true)

        // First event only seeds the timestamp; the second reaches -20° yaw, inside
        // dot 0's 3° window (target -18°) but moving too fast to shoot a still.
        engine.onSensorChanged(gyroEvent(1_000_000_000L, 0f, 0f, 0f))
        yawAtRate(engine, 2_000_000_000L, 20f)
        assertEquals(0, requests, "moving too fast to shoot")
        assertEquals(GuideDotState.CAPTURING, engine.guideDots.value[0].state)

        // Steady on the next sample: exactly one request, registered at the sampled pose.
        engine.onSensorChanged(gyroEvent(3_000_000_000L, 0f, 0f, 0f))
        assertEquals(1, requests)
        assertEquals(1, engine.frameCount.value)
        assertEquals(GuideDotState.CAPTURED, engine.guideDots.value[0].state)
        assertEquals(-20f, sampled[0], 0.01f)
        // The preview stream is not consumed by a grid sweep.
        engine.stopSweep()
        engine.reset()
    }

    @Test fun failedStillReleasesTheDotForARetry() {
        val engine = PanoramaEngine(context)
        var requests = 0
        var deliver: ByteArray? = null
        engine.stillRequester = { _, _, _, onDone ->
            requests++
            onDone(deliver)
        }
        engine.startSweep(grid = true)
        engine.onSensorChanged(gyroEvent(1_000_000_000L, 0f, 0f, 0f))
        yawAtRate(engine, 2_000_000_000L, 20f)
        engine.onSensorChanged(gyroEvent(3_000_000_000L, 0f, 0f, 0f))
        assertEquals(1, requests)
        assertEquals(0, engine.frameCount.value, "a null still registers nothing")
        assertEquals(GuideDotState.PENDING, engine.guideDots.value[0].state)

        // The slot is free again: the next steady sample re-requests the same dot.
        engine.onSensorChanged(gyroEvent(4_000_000_000L, 0f, 0f, 0f))
        assertEquals(2, requests)
        deliver = jpeg()
        engine.onSensorChanged(gyroEvent(5_000_000_000L, 0f, 0f, 0f))
        assertEquals(3, requests)
        assertEquals(1, engine.frameCount.value)
        assertEquals(GuideDotState.CAPTURED, engine.guideDots.value[0].state)
        engine.stopSweep()
    }

    @Test fun stillsAfterTheSweepEndedAreDropped() {
        val engine = PanoramaEngine(context)
        var finish: ((ByteArray?) -> Unit)? = null
        engine.stillRequester = { _, _, _, onDone -> finish = onDone }
        engine.startSweep(grid = true)
        engine.onSensorChanged(gyroEvent(1_000_000_000L, 0f, 0f, 0f))
        yawAtRate(engine, 2_000_000_000L, 20f)
        engine.onSensorChanged(gyroEvent(3_000_000_000L, 0f, 0f, 0f))
        val callback = assertNotNull(finish)
        engine.stopSweep()
        callback(jpeg())
        assertEquals(0, engine.frameCount.value, "a late still does not join the sweep")
    }

    @Test fun aStaleStillCannotCloseTheNextSweepsDot() {
        val engine = PanoramaEngine(context)
        var finish: ((ByteArray?) -> Unit)? = null
        engine.stillRequester = { _, _, _, onDone -> finish = onDone }
        engine.startSweep(grid = true)
        engine.onSensorChanged(gyroEvent(1_000_000_000L, 0f, 0f, 0f))
        yawAtRate(engine, 2_000_000_000L, 20f)
        engine.onSensorChanged(gyroEvent(3_000_000_000L, 0f, 0f, 0f))
        val callback = assertNotNull(finish)
        // Restart with the capture still outstanding: the orphaned bytes belong to
        // the finished session, so they must neither register nor close dot 0.
        engine.stopSweep()
        engine.startSweep(grid = true)
        callback(jpeg())
        assertEquals(0, engine.frameCount.value)
        assertEquals(GuideDotState.CAPTURING, engine.guideDots.value[0].state)
        engine.stopSweep()
    }

    @Test fun uprightStillPassesThroughWhenAlreadyUpright() {
        val bytes = jpeg()
        val still = CapturedStill(
            jpegBytes = bytes, jpegWidth = 24, jpegHeight = 16,
            metadata = StillCaptureMetadata(
                rotationDegrees = 0, mirrored = false,
            ),
        )
        // Landscape back-lens frames are already upright: no decode, no re-encode.
        assertSame(bytes, uprightStillToJpeg(still))
    }

    @Test fun uprightStillRotatesAndReencodes() {
        val still = CapturedStill(
            jpegBytes = jpeg(), jpegWidth = 24, jpegHeight = 16,
            metadata = StillCaptureMetadata(
                rotationDegrees = 90, mirrored = false,
            ),
        )
        val out = assertNotNull(uprightStillToJpeg(still))
        assertTrue(out.isNotEmpty())
        val opts = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        BitmapFactory.decodeByteArray(out, 0, out.size, opts)
        assertEquals(16, opts.outWidth, "a 90° rotation swaps the axes")
        assertEquals(24, opts.outHeight)
    }
}
