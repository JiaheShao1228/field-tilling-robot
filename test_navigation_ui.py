"""检查全屋扫描按钮流程下发的指令序列（点到点入口已移除）。"""
import io
import json
import base64
import tempfile
import time
import tkinter as tk
import unittest
import zlib
from unittest.mock import patch

from PIL import Image

from app import Dashboard


class Process(object):
    def __init__(self):
        self.stdin = io.StringIO()

    def poll(self):
        return None

    def submit(self, messages, **_options):
        for message in messages:
            self.stdin.write(json.dumps(message) + '\n')
        return True


def kinds(process):
    return [json.loads(line)['type'] for line in
            process.stdin.getvalue().splitlines()]


class ScanUiTest(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.ui = Dashboard(self.root)
        self.ui.connected = True
        self.ui.auto_mode = True
        self.ui.process = Process()
        self.ui.ssh_output = self.ui.process
        self.ui.saved_map_info = {'name': 'hector_test'}
        self.ui.saved_plan_start = [0.0, 0.0]
        self.ui.initial_heading.set(30.0)
        self.ui.auto_gate_ready = True
        self.ui.yaw_data = {'phase': 'DONE'}
        self.ui.home_locked = True
        self.ui.coverage_data = {'phase': 'PREPARED'}
        self.ui.amcl_pose = {'x': 0.0, 'y': 0.0, 'yaw': .5,
                             'stamp_age': .1, 'sigma_xy': .06,
                             'sigma_yaw': .08}
        self.ui.amcl_received_at = time.monotonic()

    def tearDown(self):
        self.root.destroy()

    def test_retains_last_checked_pose_on_its_map_during_localisation_loss(self):
        self.ui.use_checked_map_pose = True
        self.ui.checked_map_name = 'hector_test'
        self.ui.checked_map_pose = (1.2, 0.7, .2)
        self.ui.checked_map_pose_at = time.monotonic()-5.
        self.ui.auto_map_state = 'AMCL_SCAN_MISMATCH'
        self.assertEqual(self.ui.route_display_pose(), (1.2, 0.7, .2))
        self.assertTrue(self.ui.displayed_pose_is_stale())
        self.ui.refresh_localization()
        self.assertIn('上次确认', self.ui.loc_text.get())

        self.ui.saved_map_info['name'] = 'another_map'
        self.assertIsNone(self.ui.route_display_pose())
        self.ui.saved_map_info['name'] = 'hector_test'
        self.ui.checked_map_pose_at = time.monotonic()
        self.ui.auto_map_state = 'READY'
        self.assertFalse(self.ui.displayed_pose_is_stale())

    def test_saved_map_updates_scan_preview_without_popup(self):
        image = b'P5\n16 16\n255\n' + bytes([205] * 256)
        event = {'type': 'map_image', 'name': 'room_test_inline',
                 'yaml': 'image: room_test_inline.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n',
                 'origin': [0, 0, 0], 'resolution': 0.05,
                 'pgm_zlib': base64.b64encode(zlib.compress(image)).decode('ascii')}
        with tempfile.TemporaryDirectory() as folder:
            with patch('app.os.path.expanduser', return_value=folder):
                self.ui.show_map(event, open_window=False)
        self.assertEqual(self.ui.map_choice.get(), 'room_test_inline')
        self.assertEqual(self.ui.saved_map_info['name'], 'room_test_inline')
        self.assertIsNotNone(self.ui.route_map)
        self.assertIsNone(self.ui.map_window)

    def test_save_result_refreshes_map_list_and_selects_new_map(self):
        self.ui.queue_event(self.ui.generation, {
            'type': 'map_status', 'running': True,
            'message': '地图已保存：room_20261123_123456；可以继续建图'})
        self.ui.pump()
        self.assertEqual(self.ui.map_choice.get(), 'room_20261123_123456')
        self.assertEqual(kinds(self.ui.process), ['map_list', 'map_view'])
        self.ui.queue_event(self.ui.generation, {
            'type': 'map_list', 'names': ['hector_test', 'room_20261123_123456']})
        self.ui.pump()
        self.assertEqual(self.ui.map_choice.get(), 'room_20261123_123456')
        self.assertIn('room_20261123_123456', self.ui.scan_map_picker['values'])

    def test_preview_uses_amcl_without_yaw_calibration(self):
        # 预览直接锁定可信 AMCL 位姿，不触发旧的手点起点校准。
        self.ui.coverage_data = {'phase': 'IDLE'}
        self.ui.yaw_data = {}
        self.ui.home_locked = False
        self.ui.auto_action('preview')
        msg = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(msg['type'], 'coverage_home')
        self.assertEqual(msg['pose'], [0.0, 0.0, 0.5])
        self.assertEqual(self.ui.preview_pending, 'locking_home')
        self.assertNotIn('yaw_calibrate', kinds(self.ui.process))

    def test_preview_does_not_require_manual_start(self):
        self.ui.coverage_data = {'phase': 'IDLE'}
        self.ui.yaw_data = {}
        self.ui.home_locked = False
        self.ui.auto_action('preview')
        self.assertEqual(kinds(self.ui.process), ['coverage_home'])

    def test_preview_waits_for_home_lock_before_prepare(self):
        self.ui.coverage_data = {'phase': 'IDLE'}
        self.ui.auto_action('preview')
        self.assertEqual(kinds(self.ui.process), ['coverage_home'])
        self.ui.advance_preview('home_locked')
        self.assertEqual(self.ui.preview_pending, 'preparing')
        self.assertEqual(kinds(self.ui.process),
                         ['coverage_home', 'point_resume', 'coverage_cmd'])

    def test_preview_starts_auto_when_manual(self):
        # 手动模式下：预览第一步发 auto_start。
        self.ui.auto_mode = False
        self.ui.auto_action('preview')
        msg = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(msg['type'], 'auto_start')
        self.assertEqual(self.ui.preview_pending, 'starting')

    def test_advance_preview_chain(self):
        # 异步链：auto_started→AMCL→锁定起点→prepare→完成。
        self.ui.preview_pending = 'starting'
        self.ui.advance_preview('auto_started')
        self.assertEqual(self.ui.preview_pending, 'locking_home')
        self.assertEqual(kinds(self.ui.process), ['coverage_home'])
        self.ui.advance_preview('home_locked')
        self.assertEqual(self.ui.preview_pending, 'preparing')
        self.assertIn('coverage_cmd', kinds(self.ui.process))
        self.ui.advance_preview('prepared')
        self.assertIsNone(self.ui.preview_pending)

    def test_scan_start_sends_start(self):
        self.ui.auto_action('scan_start')
        msg = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(msg['type'], 'coverage_cmd')
        self.assertEqual(msg['cmd'], 'start')

    def test_scan_start_waits_for_safety_on_robot(self):
        self.ui.auto_gate_ready = False
        self.ui.update_auto_buttons()
        self.assertEqual(str(self.ui.auto_buttons['scan_start']['state']), 'normal')
        self.ui.auto_action('scan_start')
        self.assertEqual(kinds(self.ui.process), ['point_resume', 'coverage_cmd'])

    def test_view_map_does_not_pause_scan(self):
        self.ui.coverage_data = {'phase': 'RUNNING'}
        self.ui.map_action('map_view')
        self.assertEqual(kinds(self.ui.process), ['map_view'])

    def test_map_view_only_confirms_after_receiving_map(self):
        self.ui.map_choice.set('hector_test')
        self.ui.request_view_map_for_scan()
        self.assertEqual(kinds(self.ui.process), ['map_view'])
        self.assertIn('正在', self.ui.start_point_text.get())
        with patch.object(self.ui, 'show_map') as show_map:
            self.ui.queue_event(self.ui.generation,
                                {'type': 'map_image', 'name': 'hector_test'})
            self.ui.pump()
            show_map.assert_called_once()
        self.assertIn('地图已打开', self.ui.start_point_text.get())

    def test_pause_then_abort_home(self):
        self.ui.auto_action('pause')
        self.assertEqual(kinds(self.ui.process), ['point_pause', 'coverage_cmd'])
        self.ui.auto_action('abort_home')
        last = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(last['type'], 'coverage_cmd')
        self.assertEqual(last['cmd'], 'abort_home')

    def test_resume_restarts_coverage_and_point_mission(self):
        self.ui.coverage_data = {'phase': 'PAUSED'}
        self.ui.auto_action('scan_resume')
        lines = [json.loads(line) for line in self.ui.process.stdin.getvalue().splitlines()]
        self.assertEqual(lines, [{'type': 'coverage_cmd', 'cmd': 'resume'},
                                 {'type': 'point_resume'}])

    def test_stop_sends_auto_stop(self):
        self.ui.auto_action('stop')
        self.assertEqual(kinds(self.ui.process), ['auto_stop'])

    def test_checkpoint_requires_review_and_explicit_continue(self):
        self.ui.coverage_data = {'phase': 'IDLE'}
        snapshot = dict(id='checkpoint', map_name='hector_test', saved_at=1234567,
                        index=5, total=20, coverage=.32, home=[1, 2, 3])
        self.ui.show_scan_checkpoint(snapshot)
        self.assertIn('第 6/20 段', self.ui.checkpoint_text.get())
        self.ui.checkpoint_action()
        self.assertEqual(kinds(self.ui.process), ['map_view', 'coverage_cmd'])
        request = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(request['cmd'], 'check_saved')
        self.ui.queue_event(self.ui.generation, {
            'type': 'coverage_status', 'data': dict(phase='RESTORED',
                restore_id='checkpoint', checkpoint=snapshot)})
        self.ui.pump()
        self.assertEqual(kinds(self.ui.process), ['map_view', 'coverage_cmd'])
        self.ui.checkpoint_action()
        request = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(request['cmd'], 'continue_saved')

    def test_reconnected_scan_reports_actual_checkpoint_without_resuming(self):
        self.ui.ssh_output = None
        with patch.object(self.ui.connection_logger, 'info'):
            self.ui.bridge_closed('小车状态回传超时')
            self.assertIn('正在重新连接', self.ui.auto_text.get())
            process = Process()
            self.ui.process = self.ui.ssh_output = process
            self.ui.queue_event(self.ui.generation, {'type': 'hello', 'auto_mode': False})
            self.ui.pump()
        self.assertIn('正在读取', self.ui.auto_text.get())
        self.ui.queue_event(self.ui.generation, {'type': 'scan_checkpoint', 'data': None})
        self.ui.pump()
        self.assertIn('没有可续扫的进度', self.ui.auto_text.get())
        self.assertEqual(kinds(process), ['map_list'])
        self.assertFalse(self.ui.scan_reconnect_pending)

    def test_camera_frame_does_not_collapse_preview(self):
        self.root.update_idletasks()
        height = self.ui.camera_view.winfo_height()
        jpeg = io.BytesIO()
        Image.new('RGB', (640, 480), (50, 110, 190)).save(jpeg, 'JPEG')
        self.ui.queue_event(self.ui.generation, {
            'type': 'camera', 'jpeg': base64.b64encode(jpeg.getvalue()).decode('ascii')})
        self.ui.pump()
        self.root.update_idletasks()
        self.assertGreaterEqual(height, 235)
        self.assertEqual(self.ui.camera_view.winfo_height(), height)
        self.assertGreater(self.ui.camera_image.height(), 100)
        self.ui.clear_camera_view()
        self.assertIsNone(self.ui.camera_image)

    def test_camera_stop_requires_manual_mode_and_waits_for_board(self):
        self.ui.update_camera_buttons()
        self.assertEqual(str(self.ui.camera_stop_button['state']), 'disabled')
        self.ui.stop_camera()
        self.assertEqual(kinds(self.ui.process), [])
        self.ui.auto_mode = False
        self.ui.stop_camera()
        self.assertEqual(kinds(self.ui.process), ['camera_stop'])
        self.assertEqual(self.ui.camera_request, 'stop')
        self.assertFalse(self.ui.camera_off)
        self.ui.queue_event(self.ui.generation, {'type': 'camera_status', 'state': 'off'})
        self.ui.pump()
        self.assertTrue(self.ui.camera_off)
        self.assertIsNone(self.ui.camera_request)
        self.assertEqual(self.ui.camera_text.get(), '摄像头：已关闭')
        self.ui.start_camera()
        self.assertEqual(kinds(self.ui.process), ['camera_stop', 'camera_start'])

    def test_no_dedicated_amcl_button(self):
        # AMCL 常驻后台使用：界面只保留预览/开始/暂停/继续/回起点/退出。
        self.assertEqual(sorted(self.ui.auto_buttons),
                         ['abort_home', 'pause', 'preview', 'scan_offline', 'scan_resume',
                          'scan_start', 'stop'])

    def test_offline_scan_disconnects_only_after_board_arms(self):
        self.ui.auto_mode = False
        self.ui.saved_map_info = None
        self.ui.map_choice.set('room_test_offline')
        self.ui.auto_action('scan_offline')
        self.assertEqual(kinds(self.ui.process), ['map_view', 'auto_start'])
        self.assertEqual(json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])['name'],
                         'room_test_offline')
        self.assertTrue(self.ui.offline_pending)
        self.assertTrue(self.ui.connected)
        self.ui.queue_event(self.ui.generation, {
            'type': 'auto_status', 'auto_mode': True})
        self.ui.pump()
        request = json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])
        self.assertEqual(request, {'type': 'coverage_cmd', 'cmd': 'prepare_offline',
                                   'name': 'room_test_offline'})
        with patch.object(self.ui, 'disconnect') as disconnect:
            self.ui.queue_event(self.ui.generation, {'type': 'coverage_status', 'data':
                {'phase': 'PREPARED', 'offline_armed': True, 'scan_map_name': 'old_map'}})
            self.ui.pump()
            disconnect.assert_not_called()
            self.ui.queue_event(self.ui.generation, {'type': 'coverage_status', 'data':
                {'phase': 'PREPARED', 'offline_armed': True, 'scan_map_name': 'room_test_offline'}})
            self.ui.pump()
            disconnect.assert_called_once_with(offline=True)

    def test_offline_scan_stops_old_map_before_loading_selected_one(self):
        self.ui.map_choice.set('room_new')
        self.ui.auto_action('scan_offline')
        self.assertEqual(kinds(self.ui.process), ['auto_stop'])
        self.ui.queue_event(self.ui.generation, {'type': 'auto_status', 'auto_mode': False})
        self.ui.pump()
        self.assertEqual(kinds(self.ui.process), ['auto_stop', 'map_view', 'auto_start'])
        self.assertEqual(json.loads(self.ui.process.stdin.getvalue().splitlines()[-1])['name'],
                         'room_new')

    def test_finish_marker_waits_for_prepare_and_entry(self):
        def report(phase, index=0):
            self.ui.queue_event(self.ui.generation, {'type': 'coverage_status',
                'data': {'phase': phase, 'home': [2.5, 1.5, 0.0],
                         'route': [[2.5, 1.5, 0.0]],
                         'entry_required': True,
                         'entry_path': [[1.0, 1.5], [2.5, 1.5]],
                         'current_segment': index}})
            self.ui.pump()

        report('IDLE')
        self.assertIsNone(self.ui.coverage_home_point)
        report('PREPARED')
        self.assertIsNone(self.ui.coverage_home_point)
        self.assertEqual(self.ui.coverage_entry_point, [2.5, 1.5, 0.0])
        report('RUNNING', 1)
        self.assertEqual(self.ui.coverage_home_point, [2.5, 1.5, 0.0])


if __name__ == '__main__':
    unittest.main()
