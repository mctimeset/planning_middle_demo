import unittest
from unittest.mock import patch

from interop.mesh_maps import deploy_fleet


class DeploymentCacheTests(unittest.TestCase):
    def test_equal_air_footprints_keep_quad_ground_clearance_separate(self):
        formation=dict(formation=dict(units=[
            dict(unit_id='P',platform_class='PLANE',altitude_m=300,position=[0,0]),
            dict(unit_id='Q',platform_class='QUAV',altitude_m=300,position=[0,0])]),
            constraints=[dict(type='no_go',applies_to='all',height_m=1,
                area=dict(polygon=[[-2,-2],[2,-2],[2,2],[-2,2]]))])
        doc=dict(bounds=[-100,-100,100,100],nodes=[[-20,0],[0,0],[20,0]])
        with patch('motion_contract.envelope',return_value=dict(footprint_radius_m=1)):
            deploy_fleet(formation,doc)
        plane,quad=formation['formation']['units']
        self.assertEqual(plane['position'],dict(x=-20,y=0))
        self.assertEqual(quad['position'],dict(x=20,y=0))
