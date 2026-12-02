import unittest
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from app import Dashboard, connection_candidates, desired_velocity


class ControlKeysTest(unittest.TestCase):
    def test_single_keys(self):
        self.assertEqual(desired_velocity({'w'}), (0.05, 0.0))
        self.assertEqual(desired_velocity({'s'}), (-0.03, 0.0))
        self.assertEqual(desired_velocity({'a'}), (0.0, 0.30))
        self.assertEqual(desired_velocity({'d'}), (0.0, -0.30))

    def test_combined_and_conflicting_keys(self):
        self.assertEqual(desired_velocity({'w', 'a'}), (0.05, 0.30))
        self.assertEqual(desired_velocity({'w', 's'}), (0.0, 0.0))
        self.assertEqual(desired_velocity({'a', 'd'}), (0.0, 0.0))
        self.assertEqual(desired_velocity(set()), (0.0, 0.0))

    def test_adjustable_speed_and_reverse_cap(self):
        self.assertEqual(desired_velocity({'w', 'd'}, 0.08, 0.45), (0.08, -0.45))
        self.assertEqual(desired_velocity({'s'}, 0.08, 0.45, 0.05), (-0.05, 0.0))
        self.assertEqual(desired_velocity({'s'}, 0.02, 0.15, 0.02), (-0.02, 0.0))

    def test_known_robot_addresses_fallback_without_overriding_custom_host(self):
        addresses = ['192.0.2.120', '198.51.100.42', '203.0.113.43', '192.0.2.12']
        for host in ['tarkbot.local', *addresses]:
            self.assertEqual(connection_candidates(host), [*addresses, 'tarkbot.local'])
        self.assertEqual(connection_candidates('192.0.2.13', '192.0.2.13'),
                         [*addresses, '192.0.2.13', 'tarkbot.local'])
        self.assertEqual(connection_candidates('other.local'), ['other.local'])

    @patch('app.wifi_ssh_candidates')
    @patch('app.ping_address', return_value=False)
    @patch('app.subprocess.run')
    @patch('app.local_wifi_address', return_value='192.0.2.5')
    def test_probe_checks_all_known_ips_until_hotspot_passes(
            self, wifi_address, run, ping, scan):
        run.side_effect = [SimpleNamespace(returncode=255)] * 3 + [
            SimpleNamespace(returncode=0)]
        dashboard = SimpleNamespace(last_discovered_host=None, queue_event=Mock(),
                                    connection_logger=Mock())

        Dashboard.probe_hosts(dashboard, 'tarkbot.local', 'test-key', 7)

        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual([cmd[-2] for cmd in commands],
                         ['xtark@192.0.2.120', 'xtark@198.51.100.42',
                          'xtark@203.0.113.43', 'xtark@192.0.2.12'])
        for command in commands:
            self.assertIn('StrictHostKeyChecking=yes', command)
            self.assertIn('HostKeyAlias=192.0.2.120', command)
        scan.assert_not_called()
        dashboard.queue_event.assert_called_with(7, {
            'type': 'probe_ok', 'host': '192.0.2.12', 'key': 'test-key',
            'host_key_alias': '192.0.2.120',
            'source_address': '192.0.2.5',
        })


if __name__ == '__main__':
    unittest.main()
