"""Empirical table-contact targets; not a universal rubber/racket model."""
from dataclasses import dataclass
from importlib.resources import files
import json
import math
import numpy as np
from ping_pong_sim.ball_physics import RADIUS, MASS, INERTIA
from ping_pong_sim.literature_models import UnsupportedRegime


@dataclass(frozen=True)
class RubberNormalRestitution:
    # Karasawa et al.2021 Eq6. EI must be supplied; no fictitious generic blade.
    blade_flexural_rigidity_N_m2: float
    rubber_factor: float = .88

    def __post_init__(self):
        if not math.isfinite(self.blade_flexural_rigidity_N_m2) or self.blade_flexural_rigidity_N_m2<=0:
            raise ValueError('Positive measured blade flexural rigidity required')
        if not math.isfinite(self.rubber_factor) or not 0<self.rubber_factor<=1:
            raise ValueError('Rubber factor must be in (0,1]')

    def coefficient(self,normal_speed):
        if not math.isfinite(normal_speed) or not 3<=normal_speed<=25:
            raise UnsupportedRegime('Conservative non-damage reference range3–25m/s')
        e=1.19*self.rubber_factor*normal_speed**(-.25)*self.blade_flexural_rigidity_N_m2**(1/18)
        if not 0<e<=1:
            raise UnsupportedRegime('These assumed blade/rubber parameters yield nonpassive restitution')
        return e


@dataclass(frozen=True)
class InabaTableContact:
    material: str = 'plastic'

    def __post_init__(self):
        if self.material not in ['plastic','celluloid']:
            raise ValueError('Material must be plastic or celluloid')

    def parameters(self, velocity, spin):
        v,w=np.asarray(velocity,dtype=float),np.asarray(spin,dtype=float)
        if v.shape!=(3,) or w.shape!=(3,) or not np.isfinite([v,w]).all():
            raise ValueError('Expected finite 3-vectors')
        if v[2]>=0 or abs(v[1])>1e-7 or abs(w[0])+abs(w[2])>1e-7 or v[0]*w[1]>1e-7:
            raise UnsupportedRegime('Inaba reference restricted to planar incoming backspin')
        un=-v[2]
        slip=v.copy();slip[2]=0;slip+=np.cross(w,[0,0,-RADIUS])
        cp=float(np.linalg.norm(slip))
        d=json.loads(files('ping_pong_sim.data').joinpath('inaba2017.json').read_text())
        if not 8 <= 3.6*un <= 38 or not 20 <= 3.6*cp <= 160:
            raise UnsupportedRegime('Outside plotted normal/slip speed support; no silent extrapolation')
        fit=d['fits'][self.material]
        e=fit['e_intercept']+fit['e_slope_per_kmh']*3.6*un
        mu=fit['mu_intercept']+fit['mu_slope_per_kmh']*3.6*cp
        return {'restitution':e,'friction':mu,'normal_speed_m_s':float(un),
                'slip_speed_m_s':cp,'source_doi':d['source']['doi'],
                'material':self.material,'assignment':'original Figure1, not conflicting Results prose'}

    def rebound(self,velocity,spin):
        v,w=np.asarray(velocity,dtype=float).copy(),np.asarray(spin,dtype=float).copy()
        p=self.parameters(v,w)
        slip=v.copy();slip[2]=0;slip+=np.cross(w,[0,0,-RADIUS])
        jn=MASS*(1+p['restitution'])*(-v[2])
        jt=min(p['friction']*jn,MASS*np.linalg.norm(slip)/(1+MASS*RADIUS**2/INERTIA))
        impulse=-jt*slip/np.linalg.norm(slip)
        v+=impulse/MASS;v[2]=-p['restitution']*velocity[2]
        w+=np.cross([0,0,-RADIUS],impulse)/INERTIA
        return v,w,p

    @staticmethod
    def solver_damping(restitution,stiffness=1e8):
        # Under-damped oscillator inversion: numerical starting point, not empirical damping.
        if not 0<restitution<1:
            raise ValueError('Expected restitution strictly between0and1')
        loge=-math.log(restitution)
        return 2*math.sqrt(stiffness)*loge/math.sqrt(math.pi**2+loge**2)
