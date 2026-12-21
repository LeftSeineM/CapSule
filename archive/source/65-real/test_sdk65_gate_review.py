"""Offline checks for incorrect attribution and over-constrained handoffs."""
import unittest
from sdk65_gate_review import review,margin_conflicts,doc,joint_source,ORDER

class ReviewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r=review()
        cls.limits=doc('calibration.json')['limits']

    def test_no_request_is_not_a_robot_rejection(self):
        self.assertFalse(self.r['last_submission'])
        self.assertIsNone(self.r['hardware_acceptance'])

    def test_earlier_lift_passes_only_after_home(self):
        m=self.r['first_sample_intersections']
        self.assertGreater(m['stationary_prehome']['max_arm_abs_rad'],.06)
        self.assertLess(m['post_joint_mode']['max_arm_abs_rad'],.06)
        self.assertAlmostEqual(self.r['original_lift_settled_m'],.50,places=4)

    def test_recorded_following_success_false_rejection(self):
        self.assertTrue(self.r['old_empty_passed_under_original_executor'])
        c=self.r['first_sample_intersections']['old_empty_start']['incompatible_if_commanded']['left']
        self.assertEqual([i['axis'] for i in c],[2,3])
        self.assertFalse(any(i['outside_physical_range'] for i in c))

    def test_native_home_handoff_conflict(self):
        m=self.r['first_sample_intersections']['post_home']['incompatible_if_commanded']
        self.assertEqual([len(m['left']),len(m['right'])],[2,2])

    def test_geometric_consistency_is_not_motion_approval(self):
        self.assertEqual(margin_conflicts([0,.12,-.12,0,0,0],self.limits),[])
        self.assertIsNone(self.r['hardware_acceptance'])

    def test_full_message_needed(self):
        c=self.r['observation_contract']
        self.assertFalse(c['observe']['available'])
        self.assertTrue(c['full_state_read']['available'])
        self.assertEqual(set(c['observe']['missing']),set(ORDER[-2:]))

    def test_malformed_feedback(self):
        for names,values in [(['a','a'],[0,0]),(['a'],[]),(['a'],[float('nan')])]:
            with self.assertRaises(ValueError):joint_source(names,values)

    def test_named_source_is_reordered_without_padding(self):
        names=list(reversed(ORDER))+['left_wheel_joint','right_wheel_joint']
        values=list(reversed(range(17)))+[90,91]
        self.assertEqual(joint_source(names,values)['ordered_positions'],list(range(17)))
        self.assertIsNone(joint_source(ORDER[:15],values[:15])['ordered_positions'])

    def test_historical_failure_not_lost(self):
        self.assertEqual(self.r['control_mode_calls'],{'control':1,'failure':0})
