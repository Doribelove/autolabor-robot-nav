#!/usr/bin/env python3
"""Front-only pickup decisions under fresh image, loss and measured-motion cases."""
import math
import unittest

from autolabor_fod_control.front_visual_servo import (
    FrontVisualServo, FrontServoConfig, parse_front_observations, local_point, world_point,
    observation_stamp,
)


def frame(seq, stamp, rows=(), session='test', sha='calibration'):
    return dict(schema='conbine.bev.cleaning.observations.v1',
        source_id=dict(session=session, sequence=seq), config_sha256=sha,
        observed_epoch_s=stamp, detection_cameras=['front'],
        camera_image_sizes={'front':[1280,720]}, ground_objects=list(rows))


def obj(x, y=0., label='paper', camera='front', bottom=650., confidence=.8):
    member=dict(x=x,y=y,label=label,camera=camera,confidence=confidence,
                image_bbox=[620.,bottom-20.,650.,bottom], image_anchor=[635.,bottom])
    return dict(x=x,y=y,label=label,source_cameras=[camera],members=[member])


def locked(x=1.60, y=0., bottom=650.):
    core=FrontVisualServo(); pose=(0.,0.,0.)
    d=core.observe(frame(1,100.,[obj(x,y,bottom=bottom)]),pose,pose,100.)
    core.lock_nearest(d.candidates,pose,100.)
    return core


class FrontVisualServoTest(unittest.TestCase):
    def test_front_original_member_not_fused_coordinate_or_person(self):
        row=obj(2.,.1)
        row.update(x=100.,y=100.,label='person')
        row['members'].append(obj(1.,0.,camera='left')['members'][0])
        f=frame(1,100.,[row,obj(1.6,label='person'),obj(1.8,camera='rear')])
        observations=parse_front_observations(f,(5.,4.,math.pi/2))
        self.assertEqual(1,len(observations))
        self.assertAlmostEqual(4.9,observations[0].world_x)
        self.assertAlmostEqual(6.,observations[0].world_y)
        self.assertEqual('paper',observations[0].label)

    def test_base_frame_lateral_boundary_nearest_and_lock(self):
        core=FrontVisualServo(); pose=(4.,8.,math.pi/2)
        d=core.observe(frame(1,100.,[obj(2.,3.01),obj(3.,3.),obj(4.,0.),obj(-1.)]),pose,pose,100.)
        # hypot(4,0)=4 is nearer than hypot(3,3); the closer invalid side point is ignored.
        target=core.lock_nearest(d.candidates,pose,100.)
        self.assertAlmostEqual(4.,target.x)
        closer=parse_front_observations(frame(2,100.1,[obj(1.7)]),pose)
        self.assertIs(target,core.lock_nearest(closer,pose,100.1))
        exact=FrontVisualServo()
        self.assertIsNotNone(exact.lock_nearest(d.candidates[:2],pose,100.))

    def test_rig_offset_applies_before_lateral_gate(self):
        core=FrontVisualServo(rig_pose=(.2,.3,0.))
        d=core.observe(frame(1,100.,[obj(2.,2.8)]),(0,0,0),(0,0,0),100.)
        self.assertIsNone(core.lock_nearest(d.candidates,(0,0,0),100.))

    def test_near_frame_at_initial_lock_arms_without_extra_frame(self):
        core=locked()
        self.assertTrue(core.near_armed)
        self.assertEqual('APPROACH',core.tick((0,0,0),100.).state)

    def test_fresh_loss_distance_is_measured_from_first_missing(self):
        core=locked()
        for i in range(3):
            pose=(.1+.1*i,0.,0.)
            d=core.observe(frame(i+2,100.1+.11*i),pose,pose,100.1+.11*i)
        self.assertEqual('BLIND_ADVANCE',d.state)
        self.assertAlmostEqual(.2,d.forward_m)
        self.assertEqual('BLIND_ADVANCE',core.tick((.85,0,0),100.4).state)
        d=core.tick((.900001,0,0),100.5)
        self.assertEqual('COMPLETE',d.state)
        self.assertGreaterEqual(d.forward_m,.8)
        core.mark_finished(100.5)
        self.assertEqual('SEARCH',core.state)
        observations=parse_front_observations(frame(9,100.6,[obj(1.6)]),(0,0,0))
        self.assertIsNone(core.lock_nearest(observations,(0,0,0),100.6))

    def test_cached_empty_frames_do_not_count_as_disappearance(self):
        core=locked(); empty=frame(2,100.1)
        for n in range(20):
            d=core.observe(empty,(0,0,0),(0,0,0),100.1+n*.05)
        self.assertEqual(1,core.missing_frames)
        self.assertEqual('LOSS_CONFIRM',d.state)
        self.assertEqual('STALE',core.tick((0,0,0),102.2).state)

    def test_fusion_updates_with_same_front_frame_do_not_count_as_loss(self):
        core=FrontVisualServo()
        f=frame(1,100.,[obj(1.6)])
        f['front_source_id']=dict(session='zed',sequence=10)
        f['front_observed_epoch_s']=99.9
        self.assertEqual(99.9,observation_stamp(f))
        d=core.observe(f,(0,0,0),(0,0,0),100.)
        core.lock_nearest(d.candidates,(0,0,0),100.)
        for i in range(20):
            empty=frame(i+2,100.1+i*.05)
            empty['front_source_id']=dict(session='zed',sequence=11)
            empty['front_observed_epoch_s']=100.1
            d=core.observe(empty,(0,0,0),(0,0,0),100.1+i*.05)
        self.assertEqual(1,core.missing_frames)
        self.assertEqual('LOSS_CONFIRM',d.state)

    def test_old_protocol_same_capture_time_is_not_a_new_front_frame(self):
        core=locked()
        for n in range(20):
            d=core.observe(frame(n+2,100.1),(0,0,0),(0,0,0),100.1+n*.05)
        self.assertEqual(1,core.missing_frames)
        self.assertEqual('LOSS_CONFIRM',d.state)

    def test_far_missed_target_never_blind_advances(self):
        core=locked(4.,bottom=430.)
        for i in range(15):
            d=core.observe(frame(i+2,100.1+i*.1),(0,0,0),(0,0,0),100.1+i*.1)
            self.assertNotEqual('BLIND_ADVANCE',d.state)
        self.assertEqual('LOST',d.state)
        core.clear_target(101.6)
        detections=parse_front_observations(frame(30,101.7,[obj(4.,bottom=430.)]),(0,0,0))
        self.assertIsNone(core.lock_nearest(detections,(0,0,0),101.7))
        detections=parse_front_observations(frame(31,107.,[obj(4.,bottom=430.)]),(0,0,0))
        self.assertIsNotNone(core.lock_nearest(detections,(0,0,0),107.))

    def test_near_but_side_of_brush_disappearance_is_not_pickup(self):
        core=locked(1.6,.5)
        self.assertFalse(core.near_armed)
        for i in range(13):
            d=core.observe(frame(i+2,100.1+i*.1),(0,0,0),(0,0,0),100.1+i*.1)
        self.assertEqual('LOST',d.state)

    def test_camera_fault_not_fresh_empty_and_source_change_aborts_lock(self):
        core=locked()
        bad=frame(2,100.1);bad['detection_cameras']=['rear']
        d=core.observe(bad,(0,0,0),(0,0,0),100.1)
        self.assertEqual('STALE',d.state)
        self.assertEqual(0,core.missing_frames)
        d=core.observe(frame(3,100.2,session='restart'),(0,0,0),(0,0,0),100.2)
        self.assertEqual('LOST',d.state)

    def test_reappearance_resets_loss_but_not_a_committed_pass(self):
        core=locked()
        core.observe(frame(2,100.1),(0,0,0),(0,0,0),100.1)
        d=core.observe(frame(3,100.2,[obj(1.6)]),(0,0,0),(0,0,0),100.2)
        self.assertEqual('APPROACH',d.state)
        self.assertEqual(0,core.missing_frames)
        for i in range(4):
            core.observe(frame(4+i,100.3+i*.11),(0,0,0),(0,0,0),100.3+i*.11)
        d=core.observe(frame(9,100.8,[obj(1.6)]),(0,0,0),(0,0,0),100.8)
        self.assertEqual('BLIND_ADVANCE',d.state)

    def test_detour_or_reverse_cannot_count_as_forward_pickup(self):
        for pose in ((.9,.4,0.),(.9,0.,.3),(-.06,0.,0.)):
            core=locked()
            for i in range(4):
                core.observe(frame(i+2,100.1+i*.1),(0,0,0),(0,0,0),100.1+i*.1)
            self.assertEqual('LOST',core.tick(pose,100.6).state)

    def test_stale_camera_during_pass_does_not_complete(self):
        core=locked()
        for i in range(4):
            core.observe(frame(i+2,100.1+i*.1),(0,0,0),(0,0,0),100.1+i*.1)
        d=core.tick((1.,0,0),103.)
        self.assertEqual('STALE',d.state)
        self.assertIsNone(d.goal)
        self.assertEqual('LOST',core.state)

    def test_recovered_empty_camera_does_not_reuse_old_near_evidence(self):
        core=locked()
        self.assertEqual('STALE',core.tick((0,0,0),103.).state)
        for i in range(5):
            d=core.observe(frame(i+2,103.1+i*.1),(0,0,0),(0,0,0),103.1+i*.1)
            self.assertNotEqual('BLIND_ADVANCE',d.state)
        self.assertFalse(core.near_armed)

    def test_delayed_visible_near_target_does_not_create_goal_behind_brush(self):
        core=FrontVisualServo()
        d=core.observe(frame(1,100.,[obj(1.6)]),(0,0,0),(.88,0,0),100.55)
        core.lock_nearest(d.candidates,(.88,0,0),100.55)
        self.assertTrue(core.near_armed)
        self.assertIsNone(core.tick((.88,0,0),100.55).goal)

    def test_arc_goal_heading_matches_brush_geometry(self):
        # With no truncation, removing the extra straight lead from the goal
        # yields a base pose whose front brush lies exactly on the camera point.
        core=locked(2.5,.8,bottom=450.)
        goal=core.approach_goal((0,0,0))
        brush_x=goal[0]+(core.config.brush_offset_m-core.config.approach_overrun_m)*math.cos(goal[2])
        brush_y=goal[1]+(core.config.brush_offset_m-core.config.approach_overrun_m)*math.sin(goal[2])
        self.assertAlmostEqual(2.5,brush_x,places=8)
        self.assertAlmostEqual(.8,brush_y,places=8)

    def test_geometry_at_9_5_fps_and_1_6_mps_with_all_capture_phases(self):
        # Geometry-only replay: robot poses are supplied measurements, not a
        # planner or vehicle-dynamics simulation. Test 21 possible camera phases.
        fps,speed,fy,cy,cam_x,cam_z=9.5,1.6,523.8282470703125,366.0965881347656,.96,.32
        for phase_index in range(21):
            core=FrontVisualServo();target_world=3.+phase_index/21*speed/fps
            near_frames=0;finished=None
            for n in range(40):
                now=100.+n/fps;robot=(speed*n/fps,0.,0.);x=target_world-robot[0]
                rows=[]
                if x>cam_x:
                    v=cy+fy*cam_z/(x-cam_x)
                    if 20 < v < 719:
                        rows=[obj(x,bottom=v)]
                        if v/719>=.85:near_frames+=1
                d=core.observe(frame(n+1,now,rows),robot,robot,now)
                if d.state=='SEARCH':
                    core.lock_nearest(d.candidates,robot,now)
                if d.state=='COMPLETE':finished=d;break
            self.assertGreaterEqual(near_frames,1)
            self.assertIsNotNone(finished,msg='phase %s'%phase_index)
            self.assertGreaterEqual(finished.forward_m,.8)
            self.assertLess(finished.forward_m,.8+speed/fps+.001)

    def test_550ms_latency_counts_motion_since_capture_not_receipt(self):
        fps,speed,latency=9.5,1.6,.55
        fy,cy,cam_x,cam_z=523.8282470703125,366.0965881347656,.96,.32
        for phase in range(21):
            core=FrontVisualServo();target_world=4.+phase/21*speed/fps
            completed=None;missing_capture_x=None
            for n in range(40):
                capture=(speed*n/fps,0.,0.)
                current=(capture[0]+speed*latency,0.,0.)
                stamp=100.+n/fps;x=target_world-capture[0];rows=[]
                if x>cam_x:
                    v=cy+fy*cam_z/(x-cam_x)
                    if 20<v<719:rows=[obj(x,bottom=v)]
                if not rows and core.selected is not None and missing_capture_x is None:
                    missing_capture_x=capture[0]
                d=core.observe(frame(n+1,stamp,rows),capture,current,stamp+latency)
                if d.state=='SEARCH':core.lock_nearest(d.candidates,current,stamp+latency)
                if d.state=='COMPLETE':completed=d;break
            self.assertIsNotNone(completed,msg='phase %s'%phase)
            self.assertAlmostEqual(current[0]-missing_capture_x,completed.forward_m)
            # A perpetually moving plant at this latency necessarily already
            # overshot 0.8m. The controller must not add another 0.8m at receipt.
            self.assertGreater(completed.forward_m,.8)
            self.assertAlmostEqual(speed*(latency+2/fps),completed.forward_m)


class ObservedTargetMemoryTest(unittest.TestCase):
    def memory(self, rows, stamp=100., pose=(0.,0.,0.)):
        from autolabor_fod_control.front_visual_servo import ObservedTargetMemory
        memory=ObservedTargetMemory()
        observations=parse_front_observations(frame(1,stamp,rows),pose)
        memory.update(observations,pose,stamp)
        return memory,observations

    def test_out_of_view_survives_and_uses_original_world_coordinates(self):
        memory,_=self.memory([obj(3.,1.)])
        memory.update((),(10.,2.,0.),1000.)
        self.assertEqual(1,len(memory.pending()))
        pending=memory.nearest_pending((10.,2.,0.))
        self.assertIsNotNone(pending)  # Behind is permitted for reacquisition.
        self.assertEqual((3.,1.),pending.world)
        self.assertEqual(100.,pending.observed)

    def test_associates_within_25cm_preserves_distinct_same_frame_objects(self):
        memory,_=self.memory([obj(3.),obj(3.,.15)])
        self.assertEqual(2,len(memory.pending()))
        original_ids={target.identity for target in memory.pending()}
        observations=parse_front_observations(frame(2,100.1,[obj(3.02),obj(3.02,.15)]),(0,0,0))
        memory.update(observations,(0,0,0),100.1)
        self.assertEqual(original_ids,{target.identity for target in memory.pending()})

    def test_only_five_front_classes_are_stored(self):
        memory,_=self.memory([obj(2.,label='person'),obj(3.,camera='rear'),obj(4.,label='stone')])
        self.assertEqual(['stone'],[target.label for target in memory.pending()])

    def test_lateral_limit_current_pose_and_minimum_range(self):
        memory,_=self.memory([obj(2.,3.1),obj(-3.,3.),obj(.1,0.)])
        self.assertEqual((-3.,3.),memory.nearest_pending((0,0,0)).world)
        memory.finish((-3.,3.))
        self.assertIsNone(memory.nearest_pending((0,0,0)))
        # Rotating the robot changes which world points lie in the lateral band.
        self.assertEqual((2.,3.1),memory.nearest_pending((0,0,math.pi/2)).world)

    def test_attempt_once_until_a_genuinely_new_source_stamp(self):
        memory,observations=self.memory([obj(3.)])
        target=memory.nearest_pending((0,0,0))
        memory.mark_attempt(target,100.5)
        self.assertIsNone(memory.nearest_pending((0,0,0)))
        # Repeated cached observations must not reset the attempted status.
        memory.update(observations,(0,0,0),101.)
        self.assertIsNone(memory.nearest_pending((0,0,0)))
        old=parse_front_observations(frame(2,100.4,[obj(3.)]),(0,0,0))
        memory.update(old,(0,0,0),101.)
        self.assertIsNone(memory.nearest_pending((0,0,0)))
        new=parse_front_observations(frame(3,100.6,[obj(3.)]),(0,0,0))
        memory.update(new,(0,0,0),101.)
        self.assertIsNotNone(memory.nearest_pending((0,0,0)))

    def test_failure_marks_attempt_again_after_intermediate_observation(self):
        memory,_=self.memory([obj(3.)])
        target=memory.nearest_pending((0,0,0));memory.mark_attempt(target,100.1)
        visible=parse_front_observations(frame(2,100.5,[obj(3.)]),(0,0,0))
        memory.update(visible,(0,0,0),100.5)
        memory.mark_attempt(target,101.)
        self.assertIsNone(memory.nearest_pending((0,0,0)))
        memory.update(visible,(0,0,0),102.)
        self.assertIsNone(memory.nearest_pending((0,0,0)))

    def test_finished_point_removed_and_suppressed_for_mission(self):
        memory,observations=self.memory([obj(3.),obj(5.)])
        self.assertEqual(1,memory.finish((3.,0.)))
        memory.update(observations,(0,0,0),101.)
        self.assertEqual([(5.,0.)],[target.world for target in memory.pending()])
        self.assertIsNone(memory.nearest_pending((0,0,0),completed=[(5.,0.)]))
        memory.reset();memory.update(observations,(0,0,0),101.)
        self.assertEqual(2,len(memory.pending()))

    def test_reacquisition_goal_faces_nearest_pending_neighbour(self):
        memory,_=self.memory([obj(3.,1.),obj(5.,1.),obj(3.,4.)])
        target=memory.nearest_pending((0,0,0))
        goal=memory.reacquire_goal(target,(0,0,0))
        self.assertEqual((-.5,1.,0.),goal)
        self.assertAlmostEqual(3.5,math.dist(goal[:2],target.world))
        # Finishing the row neighbour makes the other row direction next.
        memory.finish((5.,1.))
        goal=memory.reacquire_goal(target,(0,0,0))
        self.assertAlmostEqual(math.pi/2,goal[2])
        self.assertAlmostEqual(-2.5,goal[1])

    def test_no_neighbour_uses_robot_to_target_bearing(self):
        memory,_=self.memory([obj(3.,1.)])
        target=memory.nearest_pending((0,0,0))
        goal=memory.reacquire_goal(target,(0,0,0))
        self.assertAlmostEqual(math.atan2(1.,3.),goal[2])
        front=local_point(goal,target.world)
        self.assertAlmostEqual(3.5,front[0]);self.assertAlmostEqual(0.,front[1])


if __name__=='__main__':
    unittest.main()
