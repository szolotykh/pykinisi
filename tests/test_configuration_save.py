import struct
import unittest

from pykinisi import (ControllerError, ERROR, ErrorCode, GET_CONFIGURATION_FIELD,
                      PROTOCOL_VERSION, ProtocolError, SAVE_CONFIGURATION)
import test_sensors
from test_controller import frame


class ConfigurationSaveTests(unittest.TestCase):
    def test_session_gate_preserves_unsupported_board(self):
        for revision, patch, protocol in ((1, 0, 14), (2, 0, 14), (3, 0, 27), (3, 1, 26),
                                          (3, 99, 27), (4, 1, 27), (4, 0, 13), (99, 0, 27)):
            with self.subTest(revision=revision, patch=patch, protocol=protocol):
                client, transport, _ = test_sensors.SensorSessionTests.connect(
                    self, minor=revision, board_patch=patch, protocol=protocol)
                self.assertFalse(client.supports_configuration_save())
                before = len(transport.frames)
                with self.assertRaises(ProtocolError):
                    client.save_configuration()
                with self.assertRaises(ProtocolError):
                    client.get_configuration_field(0, 0)
                self.assertEqual(len(transport.frames), before)
                client.disconnect()

    def test_ack_field_and_write_error(self):
        for revision, patch, protocol in ((4, 0, 14), (3, 1, 27)):
            with self.subTest(revision=revision, patch=patch, protocol=protocol):
                client, transport, board = test_sensors.SensorSessionTests.connect(
                    self, minor=revision, board_patch=patch, protocol=protocol)
                self.check_storage_frames(client, transport, board)
                client.disconnect()

    def test_nano_1_0_public_capabilities(self):
        self.assertGreaterEqual(PROTOCOL_VERSION, (2, 27, 0))
        for protocol in (26, 27):
            client, _, _ = test_sensors.SensorSessionTests.connect(self, minor=3, board_patch=1, protocol=protocol)
            self.assertEqual(client.board_profile['board'], {'model': 1, 'revision': '0.3.1'})
            self.assertTrue(client.supports_board_idle())
            self.assertTrue(client.supports_driver_sleep())
            self.assertFalse(client.supports_sensor('imu'))
            self.assertFalse(client.supports_motor_current())
            self.assertFalse(client.supports_board_mounting())
            client.disconnect()
            self.assertFalse(client.supports_configuration_save())

    def check_storage_frames(self, client, transport, board):
        self.assertTrue(client.supports_configuration_save())
        requests = []
        storage_error = None

        def respond(command, message_id, payload):
            requests.append((command, payload))
            if command == SAVE_CONFIGURATION and storage_error is not None:
                transport.inject(frame(ERROR, message_id, bytes([command, storage_error])))
                return
            value = struct.pack('<d', 1024) if command == GET_CONFIGURATION_FIELD else b''
            transport.inject(frame(command, message_id, value))

        board.command_hook = respond
        self.assertIsNone(client.save_configuration())
        self.assertEqual(client.get_configuration_field(4, 1), 1024)
        self.assertEqual(requests, [(SAVE_CONFIGURATION, b''), (GET_CONFIGURATION_FIELD, bytes([4, 1]))])
        for storage_error in (ErrorCode.SENSOR_NOT_AVAILABLE, ErrorCode.INTERNAL_ERROR):
            with self.assertRaises(ControllerError) as error:
                client.save_configuration()
            self.assertEqual(error.exception.error_code, storage_error)
            self.assertEqual(client.get_configuration_field(4, 1), 1024)
