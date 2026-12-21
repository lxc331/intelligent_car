package com.carpilot.android.core

import kotlin.math.sqrt
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ControlCoreTest {
    @Test
    fun driveMappingCombinesAxesWithoutExceedingSelectedSpeed() {
        val forward = DriveMath.compute(setOf(DriveKey.FORWARD), DriveSpeed.MEDIUM)
        assertEquals(0.10, forward.vx, 1e-12)
        assertEquals(0.0, forward.vy, 1e-12)
        assertEquals(0.0, forward.wz, 1e-12)

        val diagonal = DriveMath.compute(setOf(DriveKey.FORWARD, DriveKey.STRAFE_LEFT), DriveSpeed.FAST)
        assertEquals(0.15 / sqrt(2.0), diagonal.vx, 1e-12)
        assertEquals(0.15 / sqrt(2.0), diagonal.vy, 1e-12)
        assertEquals(0.0, diagonal.wz, 1e-12)

        val rotate = DriveMath.compute(setOf(DriveKey.BACKWARD, DriveKey.TURN_RIGHT), DriveSpeed.SLOW)
        assertEquals(-0.06, rotate.vx, 1e-12)
        assertEquals(-DriveMath.TURN_SPEED_RAD_PER_SEC, rotate.wz, 1e-12)
    }

    @Test
    fun opposingKeysCancelAndZeroVectorIsRecognized() {
        val cancelled = DriveMath.compute(
            setOf(DriveKey.FORWARD, DriveKey.BACKWARD, DriveKey.TURN_LEFT, DriveKey.TURN_RIGHT),
            DriveSpeed.FAST,
        )
        assertTrue(cancelled.isStop)
        assertEquals(DriveVector(0.0, 0.0, 0.0), cancelled)
        assertFalse(DriveMath.compute(setOf(DriveKey.STRAFE_RIGHT), DriveSpeed.SLOW).isStop)
    }

    @Test
    fun localStopFilterMatchesWholePhrasesOnly() {
        listOf("停", "停止！", " 急 停 ", "Stop!", "CANCEL", "立刻停止。").forEach {
            assertTrue("应识别为停止：$it", EmergencyFilter.isStopCommand(it))
        }
        listOf("停止前进", "取消前进", "go stop now", "停下并张开夹爪", "").forEach {
            assertFalse("不应误识别为停止：$it", EmergencyFilter.isStopCommand(it))
        }
    }

    @Test
    fun stopAndTwistPayloadsUseExpectedRosTopicAndNumbers() {
        val stop = JSONObject(RosPayloads.stopTwist())
        assertEquals("publish", stop.getString("op"))
        assertEquals("/controller/cmd_vel", stop.getString("topic"))
        val msg = stop.getJSONObject("msg")
        assertEquals(0.0, msg.getJSONObject("linear").getDouble("x"), 0.0)
        assertEquals(0.0, msg.getJSONObject("linear").getDouble("y"), 0.0)
        assertEquals(0.0, msg.getJSONObject("linear").getDouble("z"), 0.0)
        assertEquals(0.0, msg.getJSONObject("angular").getDouble("z"), 0.0)
        assertTrue(RosPayloads.stopTwist().contains("\"x\":0.000000"))

        val move = JSONObject(RosPayloads.twist(DriveVector(0.06, -0.05, 0.4)))
        val moveMsg = move.getJSONObject("msg")
        assertEquals(0.06, moveMsg.getJSONObject("linear").getDouble("x"), 1e-9)
        assertEquals(-0.05, moveMsg.getJSONObject("linear").getDouble("y"), 1e-9)
        assertEquals(0.4, moveMsg.getJSONObject("angular").getDouble("z"), 1e-9)
    }

    @Test
    fun servoPayloadMapsJointIdsAndEnforcesBounds() {
        val json = JSONObject(RosPayloads.servo(mapOf(Joint.PITCH to 1300, Joint.GRIPPER to 2000), 0.8))
        assertEquals("/ros_robot_controller/pwm_servo/set_state", json.getString("topic"))
        val msg = json.getJSONObject("msg")
        assertEquals(0.8, msg.getDouble("duration"), 1e-9)
        val state = msg.getJSONArray("state")
        assertEquals(2, state.length())
        assertEquals(1, state.getJSONObject(0).getJSONArray("id").getInt(0))
        assertEquals(1300, state.getJSONObject(0).getJSONArray("position").getInt(0))
        assertEquals(0, state.getJSONObject(0).getJSONArray("offset").getInt(0))
        assertEquals(4, state.getJSONObject(1).getJSONArray("id").getInt(0))
        assertEquals(2000, state.getJSONObject(1).getJSONArray("position").getInt(0))

        var rejected = false
        try {
            RosPayloads.servo(mapOf(Joint.PITCH to 2400), 0.8)
        } catch (_: IllegalArgumentException) {
            rejected = true
        }
        assertTrue("越界舵机值必须被拒绝", rejected)
    }

    @Test
    fun validationEnvelopeAcceptsFencedJsonAndBothMoveStyles() {
        val content = """
            ```json
            {"response":"先直行，再转动云台。","actions":[
              {"type":"move","vx":0.08,"seconds":1.5},
              {"type":"servo","targets":{"pitch":1300,"gripper":1750},"duration":1.2},
              {"type":"wait","seconds":0.5},
              {"type":"stop"}
            ]}
            ```
        """.trimIndent()
        val validation = PlanValidator.validate(PlanValidator.extractJson(content))
        assertTrue(validation is PlanValidation.Valid)
        val plan = (validation as PlanValidation.Valid).plan
        assertEquals(4, plan.steps.size)
        assertEquals(3.2, plan.durationSec, 1e-9)
        assertEquals("先直行，再转动云台。", plan.response)
        assertEquals(MoveStep(0.08, 0.0, 0.0, 1.5), plan.steps[0])
        assertEquals(ServoStep(mapOf(Joint.PITCH to 1300, Joint.GRIPPER to 1750), 1.2), plan.steps[1])
        assertEquals(WaitStep(0.5), plan.steps[2])
        assertEquals(StopStep, plan.steps[3])
        assertTrue(PlanFormatter.summary(plan.steps[0]).contains("前进"))
        assertTrue(PlanFormatter.summary(plan.steps[1]).contains("云台俯仰 → 1300"))
        assertTrue(PlanFormatter.total(plan).contains("共 4 步"))
    }

    @Test
    fun emptyPlanIsValidButRequiresVisibleExplanation() {
        val valid = PlanValidator.validate("""{"response":"当前无法确认路况，请不要移动。","actions":[]}""")
        assertTrue(valid is PlanValidation.Valid)
        assertTrue((valid as PlanValidation.Valid).plan.steps.isEmpty())

        val invalid = PlanValidator.validate("""{"response":"   ","actions":[]}""")
        assertTrue(invalid is PlanValidation.Invalid)
    }

    @Test
    fun planRejectsOverspeedAndZeroMotion() {
        val tooFastForward = PlanValidator.validate(
            """{"response":"x","actions":[{"type":"move","vx":0.151,"seconds":1}]}""",
        )
        assertTrue(tooFastForward is PlanValidation.Invalid)

        // Each component is within its scalar limit, but the combined translation is not.
        val tooFastDiagonal = PlanValidator.validate(
            """{"response":"x","actions":[{"type":"move","vx":0.15,"vy":0.15,"seconds":1}]}""",
        )
        assertTrue(tooFastDiagonal is PlanValidation.Invalid)
        assertTrue((tooFastDiagonal as PlanValidation.Invalid).reason.contains("平移合成速度"))

        val zeroMove = PlanValidator.validate(
            """{"response":"x","actions":[{"type":"move","vx":0,"vy":0,"wz":0,"seconds":1}]}""",
        )
        assertTrue(zeroMove is PlanValidation.Invalid)

        val tooFastTurn = PlanValidator.validate(
            """{"response":"x","actions":[{"type":"move","wz":0.41,"seconds":1}]}""",
        )
        assertTrue(tooFastTurn is PlanValidation.Invalid)
    }

    @Test
    fun planRejectsThirteenStepAndDurationAbuseAndBadServoValues() {
        val tooLong = PlanValidator.validate(
            """{"response":"x","actions":[{"type":"wait","seconds":31}]}""",
        )
        assertTrue(tooLong is PlanValidation.Invalid)

        fun movePlan(count: Int, seconds: Double): String {
            val actions = List(count) { """{"type":"move","vx":0.06,"seconds":$seconds}""" }.joinToString(",")
            return """{"response":"x","actions":[$actions]}"""
        }
        assertTrue(PlanValidator.validate(movePlan(16, 7.5)) is PlanValidation.Valid)
        assertTrue(PlanValidator.validate(movePlan(17, 1.0)) is PlanValidation.Invalid)
        assertTrue(PlanValidator.validate(movePlan(16, 7.6)) is PlanValidation.Invalid)

        listOf(
            """{"type":"servo","targets":{"gripper":1499},"duration":1}""",
            """{"type":"servo","targets":{"pitch":1500.5},"duration":1}""",
            """{"type":"servo","targets":{"elbow":1500},"duration":1}""",
            """{"type":"servo","targets":{},"duration":1}""",
            """{"type":"servo","targets":{"pitch":1500},"duration":0.05}""",
            """{"type":"servo","targets":{"pitch":1500},"duration":10.1}""",
        ).forEach { step ->
            assertTrue("应拒绝：$step", PlanValidator.validate("""{"response":"x","actions":[$step]}""") is PlanValidation.Invalid)
        }
    }

    @Test
    fun planRejectsMalformedAmbiguousOrUnknownStructuredData() {
        listOf(
            "not json",
            """{"response":"x","actions":[],"extra":true}""",
            """{"response":"x","actions":[],"actions":[]}""",
            """{"response":"x","actions":[{"type":"shell","cmd":"id"}]}""",
            """{"response":"x","actions":[{"type":"stop","speed":1}]}""",
            """{"response":"x","actions":[{"type":"move","vx":1e999,"seconds":1}]}""",
            """{"response":"x","actions":[{"type":"wait","seconds":1,"note":"hi"}]}""",
            """{"response":"x","actions":[]} trailing""",
            """{"response":"x","actions":[{"type":"move","vx":0.06,"vx":0.12,"seconds":1}]}""",
        ).forEach { raw ->
            assertTrue("应拒绝：$raw", PlanValidator.validate(raw) is PlanValidation.Invalid)
        }
        assertEquals("""{"actions":[]}""", PlanValidator.extractJson("```\n{\"actions\":[]}\n```"))
        assertEquals("```python\n{}\n```", PlanValidator.extractJson("```python\n{}\n```"))
    }

    @Test
    fun endpointValidationAllowsHttpsAndOnlyLocalHttp() {
        assertNull(AiEndpoint.validateBaseUrl("https://api.deepseek.com"))
        assertNull(AiEndpoint.validateBaseUrl("https://dashscope.aliyuncs.com/compatible-mode/v1/"))
        assertNull(AiEndpoint.validateBaseUrl("http://10.0.2.2:8080/v1"))
        assertNull(AiEndpoint.validateBaseUrl("http://127.0.0.1:8000"))
        assertEquals("https://api.deepseek.com/chat/completions", AiEndpoint.chatCompletions(" https://api.deepseek.com/ "))
        assertEquals("http://10.0.2.2:8080/v1/chat/completions", AiEndpoint.chatCompletions("http://10.0.2.2:8080/v1"))

        assertNotNull(AiEndpoint.validateBaseUrl("http://api.deepseek.com"))
        assertNotNull(AiEndpoint.validateBaseUrl("http://192.168.1.5:8080/v1"))
        assertNotNull(AiEndpoint.validateBaseUrl("https://user:pass@example.com/v1"))
        assertNotNull(AiEndpoint.validateBaseUrl("https://example.com/v1?x=1"))
        assertNotNull(AiEndpoint.validateBaseUrl("https://example.com/v1/chat/completions"))
        assertNotNull(AiEndpoint.validateBaseUrl("ftp://example.com/v1"))
        assertNotNull(AiEndpoint.validateBaseUrl("https://example.com/v1 #bad"))
        assertNotNull(AiEndpoint.validateBaseUrl(""))
    }

    @Test
    fun aiConfigRequiresBaseUrlModelAndKeyWithoutPersistingAnything() {
        val valid = AiConfig(
            provider = AiProvider.CUSTOM,
            baseUrl = "http://10.0.2.2:8080/v1",
            model = "mock-robot",
            apiKey = "test-key",
        )
        assertNull(AiEndpoint.validate(valid))
        assertNotNull(AiEndpoint.validate(valid.copy(apiKey = "   ")))
        assertNotNull(AiEndpoint.validate(valid.copy(model = "")))
        assertNotNull(AiEndpoint.validate(valid.copy(model = "bad model")))
        assertNotNull(AiEndpoint.validate(valid.copy(baseUrl = "http://example.com/v1")))
    }

    @Test
    fun telemetryParsesQuaternionYawBatteryAndRejectsGarbage() {
        val odom = """
            {"op":"publish","topic":"/odom","msg":{"pose":{"pose":{"position":{"x":1.25,"y":-0.5},
            "orientation":{"x":0,"y":0,"z":${Math.sin(Math.PI / 4)},"w":${Math.cos(Math.PI / 4)}}}}}}
        """.trimIndent()
        val pose = TelemetryParser.parseOdom(odom)
        assertNotNull(pose)
        assertEquals(1.25, pose!!.x, 1e-9)
        assertEquals(-0.5, pose.y, 1e-9)
        assertEquals(90.0, pose.yawDegrees, 1e-6)

        // Real telemetry: A0857935 publishes Float32 data in millivolts; 10CCA58E uses voltage.
        assertEquals(BatterySnapshot(null, 12.6), TelemetryParser.parseBattery("""{"msg":{"data":12600.0}}"""))
        assertEquals(BatterySnapshot(null, 7.836), TelemetryParser.parseBattery("""{"msg":{"data":7836}}"""))
        assertEquals(BatterySnapshot(null, 7.8), TelemetryParser.parseBattery("""{"msg":{"voltage":7800}}"""))
        assertEquals(BatterySnapshot(null, 12.6), TelemetryParser.parseBattery("""{"msg":{"voltage":12.6}}"""))
        assertNull(TelemetryParser.parseBattery("""{"msg":{"data":[87,12.6]}}"""))
        assertNull(TelemetryParser.parseBattery("""{"msg":{"data":[]}}"""))
        assertNull(TelemetryParser.parseBattery("""{"msg":{"data":0}}"""))
        assertNull(TelemetryParser.parseBattery("""{"msg":{"data":"12600"}}"""))
        assertNull(TelemetryParser.parseOdom("""{"msg":{}}"""))
        assertNull(TelemetryParser.parseBattery("not-json"))

        val prompt = AiPrompts.userPrompt(
            command = "前进",
            connected = true,
            battery = BatterySnapshot(null, 7.836),
            pose = Pose(1.0, 2.0, 90.0),
        )
        assertTrue(prompt.contains("电池 7.84 V"))
        assertTrue(prompt.contains("x=1.000 m, y=2.000 m"))
    }
}
