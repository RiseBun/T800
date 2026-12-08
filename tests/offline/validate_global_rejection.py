"""Reject featureless and genuinely ambiguous geometry without any pose prior."""
import json,time
from pathlib import Path
import numpy as np
from embuddy_mapping.global_registration import GlobalRegistration
from embuddy_mapping.registration import MapRegistration
from validate_registration import room

root=Path(__file__).resolve().parents[2]
helper=root/'build/global_registration/fpfh_candidates'
rng=np.random.default_rng(7)
floor=rng.uniform([-3,-3,0],[3,3,0],(5000,3))
found,metrics=GlobalRegistration(MapRegistration(floor),helper).search(floor,np.array([0,0,1.]))
assert found is None,metrics
report={'featureless_floor_rejected':True,'floor_metrics':metrics}
scene=room()
reference=np.vstack([scene,scene+[12.,0.,0.]])
found,metrics=GlobalRegistration(MapRegistration(reference),helper).search(scene,np.array([0,0,1.]))
report.update(repeated_rooms_rejected=found is None,repeated_rooms_metrics=metrics)
out=root/'data/global_rejection_validation'/str(time.time_ns());out.mkdir(parents=True)
(out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
assert found is None,'Indistinguishable repeated rooms must not be accepted'
