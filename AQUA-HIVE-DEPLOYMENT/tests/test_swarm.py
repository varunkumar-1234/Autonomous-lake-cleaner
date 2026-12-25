import unittest

from aquahive.swarm import (CircleObstacle, CollectorState, SwarmBoat, SwarmConfig,
                            SwarmCoordinator, SwarmTrack, _global_match)


def track(track_id, stamp_s, xy, v=(0., 0.), eligible=True):
    return SwarmTrack(track_id, stamp_s, xy, v, eligible)


def collector(t, ready=True):
    return CollectorState(t, (46., 17.), (1., 0.), ready)


class SwarmTests(unittest.TestCase):
    def test_global_assignment_beats_greedy_on_pinned_fixture(self):
        s = SwarmCoordinator()
        a, b = s.step(0., [SwarmBoat("a", 0., (27.5,17.)), SwarmBoat("b", 0., (14.,17.))],
                      [track("near",0.,(28.,17.)), track("far",0.,(38.,17.))], collector(0.))
        self.assertEqual(a.track_ids, ("far",))
        self.assertEqual(b.track_ids, ("near",))
        self.assertAlmostEqual(a.station_m[0], 33.8)
        self.assertAlmostEqual(b.station_m[0], 23.8)

    def test_matching_prioritizes_cardinality_and_handles_unreachable_pairs(self):
        self.assertEqual(_global_match(((0.,2.),(3.,float("inf")))), (1,0))
        self.assertEqual(_global_match(((float("inf"),),)), (1,))

    def test_cluster_produces_one_herd_station_and_expiring_lease(self):
        s = SwarmCoordinator()
        a, = s.step(0.2,[SwarmBoat("a",0.,(14.,17.))],
                    [track("p",.2,(23.,16.)),track("q",.2,(23.,18.))],collector(.2))
        self.assertEqual(a.role,"herd")
        self.assertEqual(a.track_ids,("p","q"))
        self.assertEqual(a.aim_m,(23.,17.))
        self.assertAlmostEqual(a.valid_until_s,.7)

    def test_handoff_is_readiness_gated_and_times_out_until_exit(self):
        s = SwarmCoordinator(SwarmConfig(max_handoff_age_s=1.))
        def step(t,x,ready=True):
            a,=s.step(t,[SwarmBoat("a",t,(40.,17.))],[track("p",t,(x,17.))],collector(t,ready))
            return a.role
        self.assertEqual(step(0.,45.,False),"isolate")
        self.assertFalse(s.handoff_track_ids)
        self.assertEqual(step(.5,45.),"standby")
        self.assertEqual(s.handoff_track_ids,("p",))
        self.assertEqual(step(1.5,45.),"isolate")
        self.assertFalse(s.handoff_track_ids)
        self.assertEqual(step(2.,45.),"isolate")
        self.assertEqual(step(2.5,43.),"isolate")
        self.assertEqual(step(3.,45.),"standby")

    def test_lateral_exit_and_no_predicted_only_handoff(self):
        s = SwarmCoordinator()
        s.step(.4,[SwarmBoat("a",.4,(40.,17.))],
               [track("a",0.,(43.8,17.),(1.,0.)),track("b",.4,(45.,18.))],collector(.4))
        self.assertFalse(s.handoff_track_ids)

    def test_projection_outside_does_not_rearm_timed_out_handoff(self):
        s = SwarmCoordinator(SwarmConfig(max_handoff_age_s=1.))
        for t, stamp, velocity in [(0.,0.,(0.,0.)),(1.,1.,(0.,0.)),(2.,1.6,(0.,1.)),(3.,3.,(0.,0.))]:
            s.step(t,[SwarmBoat("a",t,(40.,17.))],
                   [track("a",stamp,(45.,17.2),velocity)],collector(t))
            self.assertEqual(s.handoff_track_ids, ("a",) if t==0. else ())

    def test_stale_future_and_ineligible_inputs_do_not_dispatch(self):
        s = SwarmCoordinator()
        a,b=s.step(2.,[SwarmBoat("a",0.,(14.,17.)),SwarmBoat("b",2.,(14.,29.))],
                   [track("stale",0.,(20.,17.)),track("future",3.,(21.,17.)),
                    track("unknown",2.,(22.,17.),eligible=False)], collector(2.))
        self.assertEqual((a.role,b.role),("hold","standby"))
        self.assertIsNone(a.station_m)
        self.assertIsNone(b.station_m)

    def test_stale_collector_and_excluded_boat_hold(self):
        s = SwarmCoordinator()
        a,=s.step(2.,[SwarmBoat("a",2.,(14.,17.))],[track("p",2.,(20.,17.))],collector(0.))
        self.assertEqual(a.role,"hold")
        a,=s.step(3.,[SwarmBoat("a",3.,(14.,17.))],[track("p",3.,(20.,17.))],
                  collector(3.),[CircleObstacle((14.,17.),1.)])
        self.assertEqual(a.role,"hold")

    def test_blocked_station_leaves_track_unserved(self):
        s = SwarmCoordinator()
        a,=s.step(0.,[SwarmBoat("a",0.,(10.,17.))],[track("p",0.,(20.,17.))],
                  collector(0.),[CircleObstacle((19.,17.),3.)])
        self.assertEqual(a.role,"standby")
        self.assertEqual(s.unserved_track_ids,("p",))

    def test_duplicate_ids_and_repeated_clock_rejected(self):
        s=SwarmCoordinator()
        with self.assertRaises(ValueError):
            s.step(0.,[SwarmBoat("a",0.,(10.,17.))]*2,[],collector(0.))
        self.assertEqual(s.step(0.,[],[],collector(0.)),())
        with self.assertRaises(ValueError):
            s.step(0.,[],[],collector(0.))


if __name__ == "__main__":
    unittest.main()
