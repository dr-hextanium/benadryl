package org.firstinspires.ftc.teamcode.core

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.w3c.dom.Element
import java.io.File
import java.lang.reflect.Modifier
import javax.xml.parsers.DocumentBuilderFactory

/**
 * config/benadryl.xml (the Robot Controller configuration) must hold every name in [HardwareNames],
 * on legal, unshared ports, so the code and the robot never drift apart.
 */
class HardwareConfigTest {
    // Unit tests run with the TeamCode module as the working directory.
    private val file = listOf(File("../config/benadryl.xml"), File("config/benadryl.xml")).firstOrNull { it.exists() }
        ?: File("../config/benadryl.xml")

    private val motorTags = setOf("goBILDA5202SeriesMotor")
    private val servoTags = setOf("Servo", "ServoFullRange")

    private class Device(val hub: String, val tag: String, val name: String, val port: Int, val bus: Int?)

    private fun devices(): List<Device> {
        val doc = DocumentBuilderFactory.newInstance().newDocumentBuilder().parse(file)
        val out = ArrayList<Device>()
        val modules = doc.getElementsByTagName("LynxModule")
        for (i in 0 until modules.length) {
            val module = modules.item(i) as Element
            val children = module.childNodes
            for (j in 0 until children.length) {
                val e = children.item(j) as? Element ?: continue
                val bus = e.getAttribute("bus").takeIf { it.isNotEmpty() }?.toInt()
                out += Device(module.getAttribute("name"), e.tagName, e.getAttribute("name"), e.getAttribute("port").toInt(), bus)
            }
        }
        val eth = doc.getElementsByTagName("EthernetDevice")
        for (i in 0 until eth.length) {
            val e = eth.item(i) as Element
            out += Device("usb", e.tagName, e.getAttribute("name"), 0, null)
        }
        return out
    }

    private fun hardwareNames(): Set<String> {
        val names = LinkedHashSet<String>()
        for (group in HardwareNames::class.java.declaredClasses) {
            if (group.simpleName == "Lights") continue // Benadryl has no robot light
            for (field in group.declaredFields) {
                if (Modifier.isStatic(field.modifiers) && field.type == String::class.java) {
                    field.isAccessible = true
                    names += field.get(null) as String
                }
            }
        }
        return names
    }

    @Test fun everyHardwareNameIsConfigured() {
        val configured = devices().map { it.name }.toSet()
        val missing = hardwareNames() - configured
        assertTrue("missing from ${file.path}: $missing", missing.isEmpty())
        assertTrue(hardwareNames().size >= 15)
    }

    @Test fun nothingExtraAndNoLight() {
        val extra = devices().map { it.name }.toSet() - hardwareNames()
        assertTrue("not in HardwareNames: $extra", extra.isEmpty())
    }

    @Test fun namesAreUnique() {
        val names = devices().map { it.name }
        assertEquals(names.toSet().size, names.size)
    }

    @Test fun portsAreLegalAndUnshared() {
        val used = HashSet<String>()
        for (d in devices()) {
            val kind = when {
                d.tag in motorTags -> "motor".also { assertTrue(d.name, d.port in 0..3) }
                d.tag in servoTags -> "servo".also { assertTrue(d.name, d.port in 0..5) }
                d.tag == "AnalogInput" -> "analog".also { assertTrue(d.name, d.port in 0..3) }
                d.bus != null -> "i2c${d.bus}".also { assertTrue(d.name, d.bus in 0..3) }
                d.tag == "EthernetDevice" -> "eth"
                else -> error("unknown device type ${d.tag} for ${d.name}")
            }
            assertTrue("${d.hub} $kind ${d.port} used twice", used.add("${d.hub}/$kind/${d.port}"))
        }
    }

    @Test fun turretServosAndFeedbackShareTheControlHub() {
        val hubs = devices().filter {
            it.name in setOf(HardwareNames.Turret.SERVO_LEFT, HardwareNames.Turret.SERVO_RIGHT, HardwareNames.Turret.ENCODER)
        }.map { it.hub }.toSet()
        assertEquals(setOf("Control Hub"), hubs)
    }
}
