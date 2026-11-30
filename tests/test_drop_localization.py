"""Release confidence must account for correlation and invalid sensor data."""
from pathlib import Path
import sys
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_mission_control'))
from jar_mission_control.localization_quality import localization_quality


def covariance():
    c=[0.]*36
    c[0]=c[7]=.0004
    c[35]=.0025
    return c


def check(c,age=.2):
    return localization_quality(c,age,1.,.03,.08)


def test_good_localization_and_correlated_position_uncertainty():
    c=covariance()
    assert check(c)['ok']
    c[0]=c[7]=.0008
    c[1]=c[6]=.0007
    assert not check(c)['ok']  # Each diagonal alone is below the threshold.


@pytest.mark.parametrize('age',[-.1,1.01,float('nan'),float('inf')])
def test_stale_or_future_amcl_is_not_release_permission(age):
    assert not check(covariance(),age)['ok']


@pytest.mark.parametrize('index,value',[(0,-.01),(7,float('nan')),(35,.01),(35,float('inf')),(1,.1)])
def test_bad_covariance_or_heading_is_not_release_permission(index,value):
    c=covariance();c[index]=value
    assert not check(c)['ok']


def test_non_positive_semidefinite_position_covariance_is_rejected():
    c=covariance();c[1]=c[6]=.002
    assert check(c)['reason']=='invalid_covariance'
