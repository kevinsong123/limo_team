"""Wall-clearance routing regressions that do not need ROS or Gazebo."""
from types import SimpleNamespace
import numpy as np
import cv2
import pytest
from limo_racing.clearance_policy import (
    sample_raster, clearance_stats, push_to_clearance_center, choose_clearance_first)


def build_annulus():
    res=.025
    raster=SimpleNamespace(resolution=res, origin_x=-5.,origin_y=-5.)
    n=400
    y,x=np.indices((n,n))
    xx=-5.+x*res
    yy=-5.+(n-1-y)*res
    radius=np.hypot(xx,yy)
    corridor=(radius>=2.1)&(radius<=3.25)
    field=cv2.distanceTransform(corridor.astype(np.uint8),cv2.DIST_L2,5)*res
    return raster,corridor,field


def circle(radius=2.3,n=300):
    angle=np.linspace(0,2*np.pi,n,endpoint=False)
    return np.column_stack((radius*np.cos(angle),radius*np.sin(angle)))


def test_raster_coordinates_correct_and_outside_returns_zero():
    raster=SimpleNamespace(resolution=1.,origin_x=0.,origin_y=0.)
    field=np.array([[20.,21.,22.],[10.,11.,12.],[0.,1.,2.]])
    samples=sample_raster(field,np.array([[1.,0.],[1.,2.],[1.,1.],[-2.,1.]]),raster)
    assert np.allclose(samples,[1.,21.,11.,0.])


def test_center_bias_steers_line_toward_free_space_midline():
    raster,corridor,clear=build_annulus()
    inside=circle(2.30)
    improved=push_to_clearance_center(inside,corridor,raster,iterations=9)
    before=clearance_stats(inside,clear,raster)
    after=clearance_stats(improved,clear,raster)
    assert after[0]>before[0]+.10
    assert after[1]>before[1]+.10
    assert max(np.linalg.norm(improved-inside,axis=1))<=.28+1e-8


def test_safety_wins_over_lap_time_when_selecting_global_route():
    slow=(circle(2.7),np.ones(300),30.,(.40,.48,.52),'center')
    fast=(circle(2.1),np.ones(300),10.,(.26,.28,.30),'aggressive')
    route,degraded=choose_clearance_first([fast,slow],requested_min=.34)
    assert route[4]=='center' and not degraded


def test_narrow_track_explicitly_degrades_without_accepting_unsafe_path():
    narrow=(circle(),np.ones(300),20.,(.28,.32,.34),'narrow')
    route,degraded=choose_clearance_first([narrow],requested_min=.34)
    assert route[4]=='narrow' and degraded
    with pytest.raises(RuntimeError):
        choose_clearance_first([(circle(),np.ones(300),20.,(.24,.26,.29),'unsafe')])
