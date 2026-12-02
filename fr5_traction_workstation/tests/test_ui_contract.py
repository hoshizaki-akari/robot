import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class UiContractTest(unittest.TestCase):
    def test_page_exposes_only_the_two_hold_buttons(self):
        page = (ROOT / "static" / "090105.html").read_text(encoding="utf-8")
        action_ids = re.findall(r'class="action-btn[^"]*" id="([^"]+)"', page)
        self.assertEqual(["increaseBtn", "decreaseBtn"], action_ids)
        for label in ("加力", "减力", "重新校准", "恢复设备", "参数设置", "加减力速度（mm/s）"):
            self.assertIn(label, page)
        for removed in ('id="targetForceVal"', 'id="forceCoverage"', 'id="currentUser"',
                        'id="currentRole"', 'id="emergencyBtn"', 'id="startBtn"', 'id="stopBtn"', 'data-mode='):
            self.assertNotIn(removed, page)
        left_panel = page.split('<section class="left-area">', 1)[1].split('</section>', 1)[0]
        self.assertIn('<canvas id="forceCanvas"', left_panel)
        self.assertIn('id="actualForceVal">—', page)
        self.assertIn('<progress class="force-bar" id="actualForceBar"', page)
        self.assertNotIn('实时合力', page)
        self.assertNotIn('实时力曲线', page)
        self.assertIn("robotViewer", page)
        self.assertRegex(page, r'/assets/090105\.js\?v=[^"\s]+')

    def test_new_hold_and_preserved_services(self):
        script = (ROOT / "static" / "090105.js").read_text(encoding="utf-8")
        page = (ROOT / "static" / "090105.html").read_text(encoding="utf-8")
        for endpoint in ("hold", "pedal-presence", "prepare", "emergency-recover"):
            self.assertIn(f"/api/traction/{endpoint}", script)
        for removed in ("unload", "start", "stop", "enter-mode", "target", "return-zero",
                        "set-zero", "emergency-stop"):
            self.assertNotRegex(script, rf"/api/traction/{removed}['\"]")
        self.assertIn("/api/traction/export/session/", script)
        self.assertIn("/api/system/shutdown", script)
        self.assertIn("导出全部摘要", page)

    def test_dynamic_base_to_tool_rotation_uses_live_tcp_orientation(self):
        tool_to_base = (
            (-0.693470, -0.024221, 0.720078),
            (-0.719703, 0.069842, -0.690760),
            (-0.033561, -0.997264, -0.065866),
        )

        def multiply(matrix, vector):
            return tuple(sum(row[i] * vector[i] for i in range(3)) for row in matrix)

        base_to_tool = tuple(zip(*tool_to_base))
        for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
            recovered = multiply(base_to_tool, multiply(tool_to_base, axis))
            for actual, expected in zip(recovered, axis):
                self.assertAlmostEqual(actual, expected, places=5)
        viewer = (ROOT / "static" / "robot_viewer.js").read_text(encoding="utf-8")
        self.assertIn(".applyQuaternion(baseToToolQuaternion)", viewer)
        self.assertIn(".applyQuaternion(physicalToolToModelQuaternion)", viewer)


if __name__ == "__main__":
    unittest.main()
