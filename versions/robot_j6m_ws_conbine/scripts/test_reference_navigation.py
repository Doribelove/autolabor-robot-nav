import math,unittest
from types import SimpleNamespace as NS
from reference_navigation import pose_clear,reference_goal
from rectangle_track_geometry import distances

class Clearance(unittest.TestCase):
    footprint=[(1.32,.5),(1.32,-.5),(-.62,-.5),(-.62,.5)]
    def grid(self):
        return NS(info=NS(width=250,height=150,resolution=.1,origin=NS(position=NS(x=-5,y=-5),orientation=NS(x=0,y=0,z=0,w=1))),data=[0]*37500)
    def block(self,g,x0,x1,y0,y1,value=100):
        for y in range(int((y0+5)*10),int((y1+5)*10)):
            for x in range(int((x0+5)*10),int((x1+5)*10)):g.data[y*g.info.width+x]=value
    def test_full_front_attachment_checked_not_only_goal_centre(self):
        g=self.grid();self.block(g,8.9,9.2,.3,.5)
        self.assertFalse(pose_clear((8,0,0),g,self.footprint))
        self.assertTrue(pose_clear((5,0,0),g,self.footprint))
    def test_goal_inside_parked_vehicle_moves_past_it(self):
        g=self.grid();self.block(g,9,13,-1,1)
        p=[(i*.1,0,0) for i in range(181)];end=reference_goal(p,distances(p),0,g,self.footprint)
        self.assertGreater(p[end][0],16.6)
        self.assertTrue(pose_clear(p[end],g,self.footprint))
    def test_no_clear_target_is_not_a_success(self):
        g=self.grid();self.block(g,6,19,-2,2)
        p=[(i*.1,0,0) for i in range(181)]
        self.assertIsNone(reference_goal(p,distances(p),0,g,self.footprint))
    def test_unknown_and_rotated_body_checked(self):
        g=self.grid();self.block(g,0,.2,1,1.2,-1)
        self.assertFalse(pose_clear((0,0,math.pi/2),g,self.footprint))
        self.assertTrue(pose_clear((0,0,0),g,self.footprint))
    def test_grid_origin_rotation(self):
        g=self.grid();self.block(g,1,1.1,0,.1)
        g.info.origin.position.x=5;g.info.origin.position.y=-5
        g.info.origin.orientation.z=math.sin(math.pi/4);g.info.origin.orientation.w=math.cos(math.pi/4)
        self.assertFalse(pose_clear((0,0,math.pi/2),g,self.footprint))

if __name__=='__main__':unittest.main(verbosity=2)
