import unittest
import uuid
import numpy as np
from tacclaw_eval.clock_sync import ClockSample, ClockSync, REPLY
from tacclaw_eval.contracts import Frame
from tacclaw_eval.sync_observe import TimedSample, MotorFeedback, assemble, select_causal, tick_ns


class ClockAndGridTest(unittest.TestCase):
    def test_exchange_bounds(self):
        boot=uuid.uuid4()
        reply=REPLY.pack(boot.bytes, 1_000_000_000, 1_000_010_000,
                         2_000_005_000, 1_000_004_000, 1_000_006_000)
        sample=ClockSample.from_exchange(6_999_900_000, 7_000_110_000, reply)
        self.assertEqual(sample.offset_ns,6_000_000_000)
        self.assertEqual(sample.uncertainty_ns,100_000)
        self.assertEqual(sample.wall_offset_ns,1_000_000_000)
        clocks=ClockSync();clocks.add(sample)
        self.assertEqual(clocks.board_to_pc(1_000_000_000,str(boot),7_000_110_000)[0],7_000_000_000)
        self.assertIsNone(clocks.board_to_pc(1_000_000_000,'other',7_000_110_000))
        self.assertIsNone(clocks.board_to_pc(1_000_000_000,str(boot),8_100_110_000))

    def test_fixed_grid_and_causal_bound(self):
        self.assertEqual(tick_ns(100,30),1_000_000_100)
        older=TimedSample('past',1,'source',90,2,99)
        future=TimedSample('future',2,'source',99,2,99)
        undelivered=TimedSample('late',3,'source',95,1,120)
        self.assertEqual(select_causal([older,future,undelivered],100,110,20),older)
        self.assertIsNone(select_causal([older],100,110,5))

    def test_assembler_uses_source_clock_and_leaves_unverified_arm_missing(self):
        boot='boot';clocks=ClockSync();clocks.add(ClockSample(boot,7_010_000_000,1_010_000_000,
            6_000_000_000,100_000,1_000_000_000,1000))
        frames={k:[Frame(k,np.zeros(1),1_000_000_000,7_020_000_000,boot)] for k in ('camera','left','right')}
        motor=[MotorFeedback(123,2000,7_015_000_000,boot)]
        result=assemble(7_010_000_000,7_030_000_000,clocks,frames,motor)
        self.assertEqual(result.missing,('fr3',))
        self.assertEqual(result.samples['motor'].common_ns,7_000_000_000)
        self.assertEqual(result.samples['motor'].source_timestamp,2000)
        self.assertFalse(result.policy_ready)

    def test_wall_jump_resets_anchor_and_disallows_old_motor_stamp(self):
        c=ClockSync(); c.add(ClockSample('a',10_000_000_000,2_000_000_000,8_000_000_000,1000,1_000_000_000,1000))
        c.add(ClockSample('a',10_100_000_000,2_100_000_000,8_000_000_000,1000,1_010_000_000,1000))
        self.assertEqual(len(c.samples),1)
        self.assertIsNone(c.wall_to_pc(3_000_000_000,'a',10_100_000_000))
