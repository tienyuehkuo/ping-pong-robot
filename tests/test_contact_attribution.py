"""Impulse/slip decomposition is checked against exact predictor identities."""
import importlib.util,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
spec=importlib.util.spec_from_file_location('attribution',ROOT/'attribute_contact_mismatch.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def test_stopping_and_angular_impulse_identity():
    v=np.array([1.,0.,-8.]);w=np.zeros(3);n=np.array([0.,0.,1.]);u=np.zeros(3)
    p=m.predict_contact(v,w,m.SurfaceContact(),m.ContactLaw(.8,.3))
    d=m.derive(v,w,n,u,p.velocity,p.spin)
    assert p.regime=='sliding_to_sticking'
    assert d['slip_after_m_s']<1e-12
    assert abs(d['impulse_over_stopping']-1)<1e-12
    assert d['angular_impulse_balance_error_Nms']<1e-12
    assert abs(d['friction_opposition_cosine']-1)<1e-12

def test_galilean_invariance_and_sliding_bound():
    v=np.array([10.,0.,-3.]);w=np.zeros(3);n=np.array([0.,0.,1.]);u=np.zeros(3)
    p=m.predict_contact(v,w,m.SurfaceContact(),m.ContactLaw(.8,.3))
    d=m.derive(v,w,n,u,p.velocity,p.spin)
    assert p.regime=='sliding'
    assert abs(d['impulse_over_coulomb']-1)<1e-12
    boost=np.array([2.,-1.,.5])
    b=m.derive(v+boost,w,n,u+boost,p.velocity+boost,p.spin)
    for key in ('slip_before_m_s','slip_after_m_s','normal_impulse_Ns','tangential_impulse_Ns'):
        np.testing.assert_allclose(d[key],b[key],atol=1e-12)
