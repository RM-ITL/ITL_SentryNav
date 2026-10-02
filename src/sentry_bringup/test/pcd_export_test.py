"""PCD export must preserve strides, endianness, and the full map transform."""
import sys
from pathlib import Path
import numpy as np
import pytest
from geometry_msgs.msg import Transform
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0,str(Path(__file__).parents[3]/'scripts'))
from export_registered_pcd import xyz_points, rigid_matrix


@pytest.mark.parametrize('big',[False,True])
def test_padded_rows_and_endianness(big):
    data=bytearray(64)
    points=np.ndarray((2,2,3),dtype='>f4' if big else '<f4',buffer=data,strides=(32,12,4))
    points[:]=np.arange(12).reshape(2,2,3)
    msg=PointCloud2(height=2,width=2,point_step=12,row_step=32,is_bigendian=big,data=bytes(data),
        fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(['x','y','z'])])
    assert np.array_equal(xyz_points(msg),np.arange(12).reshape(4,3))
    msg.data=bytes(data[:-1])
    with pytest.raises(ValueError):xyz_points(msg)


def test_map_transform_preserves_z_and_rotation():
    t=Transform();t.translation.x=2.;t.translation.z=3.
    t.rotation.z=np.sqrt(.5);t.rotation.w=np.sqrt(.5)
    m=rigid_matrix(t)
    assert np.allclose(m@np.array([1.,0.,1.,1.]),[2.,1.,4.,1.])
    t.rotation.z=t.rotation.w=0.
    with pytest.raises(ValueError):rigid_matrix(t)
