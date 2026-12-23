"""Exercise native widgets and the rendered scene without a window server."""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from fanuc_sim_app import STYLE, C, W, Window
from kinematics import UFRAME, fk


class Desktop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])
        cls.app.setStyleSheet(STYLE)

    def test_pendant_jog_data_and_render(self):
        with (
            TemporaryDirectory() as tmp,
            patch.object(C.QStandardPaths, "writableLocation", return_value=tmp),
        ):
            w = Window()
            w.timer.stop()
            try:
                w.show()
                self.app.processEvents()
                w.step.click()
                w.tick()
                self.assertEqual(w.cell.state, "Paused")
                self.assertEqual(len(w.editor.extraSelections()), 1)
                w.run.click()
                while w.cell.state == "Running":
                    w.tick()
                self.assertTrue(w.cell.placed)
                w.reset()
                w.bank.setCurrentText("PR")
                w.table.selectRow(4)
                w.teach.click()
                np.testing.assert_allclose(w.cell.targets["PR"][4].q, w.cell.q)
                w.bank.setCurrentText("P")
                w.table.selectRow(6)
                before = w.cell.q.copy()
                w.compare_btn.click()
                np.testing.assert_array_equal(w.cell.q, before)
                for line in w.viewport.comparison:
                    self.assertGreater(len(line.get_data_3d()[0]), 1)
                w.frame.setCurrentIndex(1)
                np.testing.assert_allclose(
                    [x.value() for x in w.cart[:3]],
                    fk(w.cell.q)[:3, 3] - UFRAME,
                    atol=0.01,
                )
                w.sliders[0].setValue(250)
                self.assertEqual(w.joints[0].value(), 25)
                w.go_j.click()
                w.tick()
                w.estop.click()
                self.assertTrue(w.cell.estop)
                self.assertFalse(w.run.isEnabled())
                w.estop.click()
                w.reset()
                w.cart[0].setValue(4500)
                w.go_cart.click()
                self.assertEqual(w.cell.state, "Ready")
                self.assertIn("IK", w.statusBar().currentMessage())
                w.viewport.draw()
                self.assertFalse(w.grab().isNull())
            finally:
                w.close()
            self.assertFalse(w.recorder.error)


if __name__ == "__main__":
    unittest.main()
