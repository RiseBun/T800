"""Observe rejection metrics without changing registration/voting acceptance."""
import json,tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
from embuddy_mapping.global_registration import GlobalRegistration,record_search


class Registration:
    points=np.random.default_rng(2).uniform(-2,2,(800,3))
    def __init__(self,accepted):self.accepted=accepted
    def align(self,points,initial,**limits):
        assert limits==dict(min_overlap=.75,max_rmse=.10,min_observability=.001,max_correction_m=1.5,max_correction_rad=.5)
        return initial.copy(),dict(accepted=self.accepted,reason='' if self.accepted else 'Map overlap below threshold',
                                  overlap=.99 if self.accepted else .4,rmse_m=.04,observability=.02,
                                  correction_m=.1,correction_rad=.01)


class Helper:
    def __init__(self,cmd,**kwargs):
        Path(cmd[3]).write_text(json.dumps([np.eye(4).tolist()]))
        self.returncode=0
    def poll(self):return 0


class TwoHelpers(Helper):
    def __init__(self,cmd,**kwargs):
        super().__init__(cmd,**kwargs)
        Path(cmd[3]).write_text(json.dumps([np.eye(4).tolist(),np.eye(4).tolist()]))


class ImprovingRegistration(Registration):
    def __init__(self):super().__init__(True);self.calls=0
    def align(self,*args,**kwargs):
        transform,metrics=super().align(*args,**kwargs);self.calls+=1
        metrics['overlap']=.9 if self.calls==1 else .99
        return transform,metrics


class ThreeHelpers(Helper):
    def __init__(self,cmd,**kwargs):
        super().__init__(cmd,**kwargs);candidates=[]
        for x in (0.,.35,.7):
            t=np.eye(4);t[0,3]=x;candidates.append(t.tolist())
        Path(cmd[3]).write_text(json.dumps(candidates))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        executable=Path(tmp)/'helper';executable.touch()
        with patch('embuddy_mapping.global_registration.subprocess.Popen',Helper):
            for accepted in (False,True):
                registration=Registration(accepted)
                search=GlobalRegistration(registration,executable)
                search.competing_poses=lambda *a:([],0)
                found,metrics=search.search(registration.points,np.zeros(3))
                assert found is None and not metrics['accepted']
                row=metrics['candidate_diagnostics'][0]
                assert row['overlap']==(.99 if accepted else .4) and row['accepted']==accepted
                assert metrics['reason']==('Global candidate needs agreement from distinct initializations' if accepted else 'No verified global candidate')
        with patch('embuddy_mapping.global_registration.subprocess.Popen',TwoHelpers):
            registration=Registration(True);search=GlobalRegistration(registration,executable)
            search.competing_poses=lambda *a:([],0)
            found,metrics=search.search(registration.points,np.zeros(3))
            assert found is not None and metrics['accepted'] and metrics['global_agreeing_trials']==2
            assert len(metrics['candidate_diagnostics'])==2
            registration=ImprovingRegistration();search=GlobalRegistration(registration,executable)
            search.competing_poses=lambda *a:([],0)
            found,metrics=search.search(registration.points,np.zeros(3))
            assert found is not None and metrics['overlap']==.99 and metrics['global_agreeing_trials']==2
        with patch('embuddy_mapping.global_registration.subprocess.Popen',ThreeHelpers):
            registration=ImprovingRegistration();search=GlobalRegistration(registration,executable)
            search.competing_poses=lambda *a:([],0)
            found,metrics=search.search(registration.points,np.zeros(3))
            assert found is None and metrics['global_pose_clusters']==2
            assert metrics['reason']=='Ambiguous global matches; observe more distinct geometry'
        directory=Path(tmp)/'diagnostics'
        for index in range(12):
            record_search(directory,Registration.points,np.zeros(3),{'source_stamp_ns':index},
                          {'accepted':False,'rmse_m':float('inf'),'candidate_diagnostics':[{'reason':'test'}]})
        assert len(list(directory.glob('scan_*.npz')))==10
        latest=json.loads((directory/'latest.json').read_text())
        assert latest['source_stamp_ns']==11 and latest['source_snapshot'] is None and latest['metrics']['rmse_m'] is None
        assert len((directory/'attempts.jsonl').read_text().splitlines())==12
    print(json.dumps({'success':True,'checks':['all_rejected_candidate_metrics_retained','one_valid_trial_still_rejected',
                                             'two_agreeing_valid_trials_still_accepted','acceptance_limits_unchanged',
                                             'best_verified_cluster_representative_retained',
                                             'fixed_cluster_anchor_prevents_chained_pose_merging',
                                             'bounded_saved_scans_and_persistent_finite_json'],'motion_commands':False}))


if __name__=='__main__':main()
