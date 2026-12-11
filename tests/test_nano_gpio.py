"""Nano GPIO mapping compatibility through the serial session."""
import unittest

from pykinisi import (GET_GPIO_PIN_STATE, INITIALIZE_GPIO_PIN, SET_GPIO_PIN_STATE,
                      SET_STATUS_LED_STATE, TOGGLE_GPIO_PIN_STATE, TOGGLE_STATUS_LED_STATE,
                      ProtocolError)
import test_sensors
from test_controller import frame


class NanoGpioTests(unittest.TestCase):
    def test_four_gpio_commands_and_separate_status_led(self):
        for minor, patch, protocol, allowed in ((3, 1, 26, False), (3, 1, 27, True),
                                               (3, 0, 26, True), (4, 0, 26, True)):
            with self.subTest(board=(minor, patch), protocol=protocol):
                client, transport, board = test_sensors.SensorSessionTests.connect(
                    self, minor=minor, board_patch=patch, protocol=protocol)
                board.command_hook = lambda cmd, mid, payload: transport.inject(
                    frame(cmd, mid, bytes([1]) if cmd == GET_GPIO_PIN_STATE else b''))
                before = len(transport.frames)
                calls = ((client.initialize_gpio_pin, (6, 3)), (client.set_gpio_pin_state, (6, 1)),
                         (client.get_gpio_pin_state, (6,)), (client.toggle_gpio_pin_state, (6,)))
                for method, args in calls:
                    if allowed:
                        result = method(*args)
                        if method == client.get_gpio_pin_state:
                            self.assertEqual(result, 1)
                    else:
                        with self.assertRaisesRegex(ProtocolError, '2.27'):
                            method(*args)
                client.set_status_led_state(1)
                client.toggle_status_led_state()
                expected = [(INITIALIZE_GPIO_PIN, bytes([6, 3])), (SET_GPIO_PIN_STATE, bytes([6, 1])),
                            (GET_GPIO_PIN_STATE, bytes([6])), (TOGGLE_GPIO_PIN_STATE, bytes([6]))] if allowed else []
                expected += [(SET_STATUS_LED_STATE, bytes([1])), (TOGGLE_STATUS_LED_STATE, b'')]
                self.assertEqual([(r[1], r[4:]) for r in transport.frames[before:]], expected)
                client.disconnect()
