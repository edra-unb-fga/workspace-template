import sys
from pathlib import Path
import cv2
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/aruco_perception'))
from aruco_perception.geometry import object_corners,pose_candidates


def test_metric_pose_from_calibrated_projection():
    matrix=np.array([[700.,0,320],[0,700,240],[0,0,1]])
    rotation=np.array([3.0,.1,.05]);translation=np.array([.1,-.2,2.])
    corners=cv2.projectPoints(object_corners(.5),rotation,translation,matrix,np.zeros(5))[0].reshape(4,2)
    candidates=pose_candidates(corners,.5,matrix,np.zeros(5))
    assert candidates and candidates[0][0]<1e-5
    assert np.allclose(candidates[0][2],translation,atol=1e-5)


def test_asset_dictionary_id_and_coded_size():
    asset=Path(__file__).resolve().parents[1]/'src/reference_sim/gz/models/reference_marker/materials/textures/marker.png'
    image=cv2.imread(str(asset),cv2.IMREAD_GRAYSCALE)
    detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    corners,ids,_=detector.detectMarkers(image)
    assert ids.flatten().tolist()==[7]
    assert image.shape==(1000,1000)
    assert abs(np.linalg.norm(corners[0][0][1]-corners[0][0][0])-799)<2


@pytest.mark.parametrize('size,distortion', [(float('nan'),np.zeros(5)),(.5,np.full(5,float('nan')))])
def test_nonfinite_calibration_is_rejected(size,distortion):
    with pytest.raises(ValueError,match='calibration'):
        pose_candidates(np.zeros((4,2)),size,np.eye(3),distortion)
