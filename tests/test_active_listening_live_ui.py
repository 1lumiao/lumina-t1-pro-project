import importlib.util
import threading
import unittest


@unittest.skipUnless(
    all(importlib.util.find_spec(name) for name in ("tkinter", "cv2", "PIL", "numpy")),
    "Desktop preview dependencies are unavailable",
)
class ListeningWindowTest(unittest.TestCase):
    def make_window(self, **kwargs):
        import tkinter as tk

        from tools.active_listening_live_ui import ListeningWindow

        try:
            window = ListeningWindow(cue="元仔", **kwargs)
        except tk.TclError as error:
            if "display" not in str(error).lower():
                raise
            self.skipTest(str(error))
        self.addCleanup(window._close)
        window.root.attributes("-alpha", 0)
        window.root.update()
        return window

    def test_worker_updates_keep_latest_frame_and_draw_selected_track_after_resize(self):
        import numpy as np

        window = self.make_window(on_start=lambda: None, on_stop=lambda: None, replay=True)
        latest = np.zeros((160, 320, 3), dtype=np.uint8)
        latest[:, :] = (40, 20, 10)

        def publish():
            window.publish_frame(latest, [(99, 10, 10, 15, 15)], 99)
            window.publish_frame(latest, [(1, 30, 40, 40, 50), (2, 220, 40, 40, 50)], 2)
            window.publish_status("正在回放", running=True)
            window.publish_status("转写完成")
            window.publish_command(2, "元仔，到窗边。", 3.25)

        worker = threading.Thread(target=publish)
        worker.start()
        worker.join(timeout=1)
        self.assertFalse(worker.is_alive())
        window._drain_updates()
        self.assertLessEqual(abs(window._image.width() - window._image.height() * 2), 1)
        self.assertEqual(window._command_label.cget("text"), "元仔，到窗边。")
        self.assertIn("3.25", window._command_meta.cget("text"))
        self.assertIn("2", window._command_meta.cget("text"))
        self.assertEqual(window._status_label.cget("text"), "转写完成")
        self.assertTrue(window._stop_button.instate(["!disabled"]))

        neutral, target = (
            item for item in window._canvas.find_withtag("track")
            if window._canvas.type(item) == "rectangle"
        )
        self.assertLess(window._canvas.coords(neutral)[0], window._canvas.coords(target)[0])
        self.assertNotEqual(
            window._canvas.itemcget(neutral, "outline"),
            window._canvas.itemcget(target, "outline"),
        )
        target_color = window.root.winfo_rgb(window._canvas.itemcget(target, "outline"))
        self.assertGreater(target_color[1], max(target_color[0], target_color[2]))

        initial_width = window._image.width()
        window.root.geometry("850x575")
        window.root.update()
        window._drain_updates()
        self.assertLess(window._image.width(), initial_width)
        self.assertLessEqual(abs(window._image.width() - window._image.height() * 2), 1)

    def test_new_command_updates_text_and_face_without_waiting_for_a_frame(self):
        import numpy as np

        window = self.make_window(on_start=lambda: None, on_stop=lambda: None)
        frame = np.zeros((160, 320, 3), dtype=np.uint8)
        frame[:, :] = (40, 20, 10)
        window.publish_frame(frame, [(1, 30, 40, 40, 50), (2, 220, 40, 40, 50)])
        window.publish_command(1, "元仔，到窗边。", 3.25)
        window._drain_updates()
        image = window._image
        self.assertEqual(window.root.tk.call(str(image), "get", 0, 0), (10, 20, 40))
        left = window._canvas.coords(window._canvas.find_withtag("selected")[0])[0]

        window.publish_command(2, "元仔，到门边。", 6.25)
        window._drain_updates()
        right = window._canvas.coords(window._canvas.find_withtag("selected")[0])[0]
        self.assertGreater(right, left)
        self.assertIs(window._image, image)
        self.assertEqual(window._command_label.cget("text"), "元仔，到门边。")

    def test_stop_and_close_do_not_request_release_twice(self):
        calls = []
        window = self.make_window(
            on_start=lambda: calls.append("start"), on_stop=lambda: calls.append("stop")
        )
        window._start_button.invoke()
        window._stop_button.invoke()
        self.assertEqual(calls, ["start", "stop"])
        self.assertTrue(window._start_button.instate(["disabled"]))

        window.publish_status("采集已结束", running=False)
        window._drain_updates()
        self.assertTrue(window._start_button.instate(["!disabled"]))
        window._close()
        self.assertEqual(calls, ["start", "stop"])

    def test_close_requests_release_while_capture_is_active(self):
        calls = []
        window = self.make_window(
            on_start=lambda: calls.append("start"), on_stop=lambda: calls.append("stop")
        )
        window._start_button.invoke()
        window._close()
        self.assertEqual(calls, ["start", "stop"])
