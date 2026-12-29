import unittest
from x40_bench import analyze, frame, masks_for, CASES, MIN_SPACING_MS, BATCH_CASES, batch_payload


class BenchTests(unittest.TestCase):
    def test_all_40_indices(self):
        for index in range(40):
            payload = bytearray(20)
            payload[index // 2] = 9 << (4 if index % 2 == 0 else 0)
            levels, groups = analyze(payload)
            self.assertEqual(levels[index], 9)
            self.assertEqual(sum(levels), 9)
            self.assertEqual(groups[0].motors, (index,))
            self.assertEqual(sum(x.bit_count() for x in groups[0].masks), 1)

    def test_group_order_and_distinctness(self):
        levels, groups = analyze(bytes([0x12, 0x31] + [0] * 18))
        self.assertEqual(levels[:4], (1, 2, 3, 1))
        self.assertEqual([x.motors for x in groups], [(0, 3), (1,), (2,)])
        self.assertEqual(masks_for([0, 10, 20, 30]), (0x8000,) * 4)
        self.assertEqual(len(analyze(bytes(20))[1]), 0)

    def test_exact_fifteen_levels(self):
        _, groups = analyze(bytes.fromhex("123456789abcdef0" + "00"*12))
        self.assertEqual([g.level for g in groups], list(range(1, 16)))
        self.assertEqual((len(groups)-1) * MIN_SPACING_MS, 2100)

    def test_frames_whitelisted(self):
        for effects in CASES.values():
            self.assertLessEqual(len(effects), 4)
            for motors, level, duration, delay in effects:
                p = frame(motors, level, duration)
                self.assertEqual(len(p), 20)
                self.assertEqual(p[:4], b"hh\x01\x01")
                self.assertEqual(p[19], 0x16)
                self.assertEqual(p[9:11], bytes([level, level]))
                self.assertEqual(int.from_bytes(p[7:9], "big"), duration)
                self.assertGreaterEqual(delay, MIN_SPACING_MS)
        for motors, level, duration in [([0], 36, 150), ([40], 20, 150),
                                        ([0], 20, 9000), ([0, 0], 20, 150)]:
            with self.assertRaises(ValueError):
                frame(motors, level, duration)
        with self.assertRaises(ValueError):
            analyze(bytes(19))

    def test_batch_payload(self):
        for case, effects in BATCH_CASES.items():
            p=batch_payload(case)
            self.assertEqual(len(p),len(effects)*20)
            self.assertLessEqual(len(p),120)
            for i,(motors,level,duration) in enumerate(effects):
                self.assertEqual(p[i*20:(i+1)*20],frame(motors,level,duration))
        self.assertEqual(len(batch_payload("batch6")),120)


if __name__ == "__main__":
    unittest.main()
