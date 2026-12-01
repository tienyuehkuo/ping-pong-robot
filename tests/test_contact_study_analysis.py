"""Statistical definitions and full-design bootstrap regression tests."""
import importlib.util
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
spec=importlib.util.spec_from_file_location('study_analysis',ROOT/'analyze_contact_study.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

def test_descriptive_units_and_quantiles():
    s=module.descript([1,2,3,4])
    assert s['n']==4 and s['median']==2.5 and s['mean']==2.5
    np.testing.assert_allclose(s['sd'],np.std([1,2,3,4],ddof=1))
    np.testing.assert_allclose(s['rmse'],np.sqrt(7.5))

def test_bootstrap_preserves_strata():
    rows=[]
    for i in range(1200):
        r=module.scenario(i);r['test_value']=float(r['moving'])
        rows.append(r)
    ci=module.ci_stratified(rows,'test_value')
    assert ci['mean']==[.5,.5] and ci['median']==[.5,.5]
