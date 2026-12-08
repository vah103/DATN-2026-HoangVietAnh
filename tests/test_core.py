"""Small offline tests. No checkpoints or physical robot required."""
import json
import unittest
from pathlib import Path
import numpy as np
from common.live_structure_state import align_state
from evaluation.auc import coverage_auc
from evaluation.coverage import coverage, reachable_free
from evaluation.exploration_time import thresholds
from evaluation.iou import class_iou
from evaluation.travel_distance import travel_distance
from evaluation.observed_area import area_interval
from turtlebot4.snapshot import xy_to_rc,rc_to_xy

ROOT=Path(__file__).resolve().parents[1]


class CoreTests(unittest.TestCase):
    def test_maps(self):
        catalog=json.loads((ROOT/"maps/catalog.json").read_text())
        self.assertEqual(len(catalog),5)
        for item in catalog.values():
            a=np.load(str(ROOT/"maps"/item["file"]),allow_pickle=False)
            self.assertEqual(a.ndim,2)
            self.assertTrue(np.isin(a,[0,1]).all())
            for rc in item["poses"].values():
                self.assertEqual(a[tuple(rc)],0)

    def test_coverage(self):
        gt=np.array([[0,0,1],[1,0,1],[0,1,0]])
        obs=np.array([[0,.5,1],[1,0,1],[.5,1,.5]])
        scope=reachable_free(gt,(0,0))
        self.assertEqual(int(scope.sum()),3)
        self.assertAlmostEqual(coverage(obs,gt,scope),2/3)
        self.assertAlmostEqual(coverage_auc([.2,.6],4),.5)
        self.assertEqual(thresholds([.1,.5,.95])["t90"],2)
        self.assertIsNone(thresholds([.1,.5,.95])["t99"])

    def test_iou(self):
        p=np.array([[1,0],[1,0]],bool)
        g=np.array([[1,1],[0,0]],bool)
        a,b,c=class_iou(p,g,np.ones((2,2),bool))
        self.assertAlmostEqual(a,1/3)
        self.assertAlmostEqual(b,1/3)
        self.assertAlmostEqual(c,1/3)

    def test_area_distance(self):
        self.assertAlmostEqual(travel_distance([[0,0],[3,4],[3,5]]),6)
        self.assertAlmostEqual(area_interval([0,1,2],[2,4,6],2)["mean_area_m2"],3)

    def test_structure_alignment(self):
        a=[2,2,0.,0.,.1,0.]
        b=[4,5,-.2,-.1,.1,0.]
        s={"lab_full":np.array([[1,2],[3,4]]),"next_id":12}
        v=align_state(s,a,b)
        self.assertTrue(np.array_equal(v["lab_full"][1:3,2:4],s["lab_full"]))
        self.assertEqual(v["next_id"],12)
        self.assertIsNone(align_state(s,a,[2,2,.05,0.,.1,0.]))
        self.assertEqual(xy_to_rc(b,*rc_to_xy(b,(1,2))),(1,2))


if __name__=="__main__":
    unittest.main()
