import datetime
import unittest

from build_version import MAX_FIRMWARE_LENGTH, firmware_id, header_text

NOW = datetime.datetime(2026, 12, 16, 17, 5)


class FirmwareIdTest(unittest.TestCase):
    def test_clean_build_is_tag_and_commit(self):
        self.assertEqual("22.10.07+g897e185", firmware_id("22.10.07", "897e185", False, NOW))

    def test_dirty_build_adds_build_time(self):
        self.assertEqual("22.10.07+g897e185.dirty.1705", firmware_id("22.10.07", "897e185", True, NOW))

    def test_dirty_builds_a_minute_apart_differ(self):
        later = NOW + datetime.timedelta(minutes=1)
        self.assertNotEqual(firmware_id("1.0", "abc1234", True, NOW), firmware_id("1.0", "abc1234", True, later))

    def test_no_tag_uses_zero_version(self):
        self.assertEqual("0.0.0+gabc1234", firmware_id(None, "abc1234", False, NOW))

    def test_outside_git_is_just_the_version(self):
        self.assertEqual("0.0.0", firmware_id(None, None, True, NOW))

    def test_long_tag_is_cut_to_the_limit_keeping_the_build_part(self):
        firmware = firmware_id("v" + "9" * 30, "abc1234", True, NOW)
        self.assertEqual(MAX_FIRMWARE_LENGTH, len(firmware))
        self.assertTrue(firmware.endswith("+gabc1234.dirty.1705"))


class HeaderTextTest(unittest.TestCase):
    def test_defines_both_values(self):
        text = header_text("1.0+gabc1234", "2026-12-16")
        self.assertIn('#define CAPI_FIRMWARE "1.0+gabc1234"\n', text)
        self.assertIn('#define CAPI_FIRMWARE_DATE "2026-12-16"\n', text)


if __name__ == "__main__":
    unittest.main()
