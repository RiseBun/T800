"""Exercise bounded commands and fail-closed jog behavior without ROS."""
import copy
import json
from motion_jog_guard import JogGuard, ZERO, inhibit, validate_command


def snapshot(now=10.):
    return {k: dict(at=now, **v) for k,v in {
        'motion': {'state':'rl_basic'}, 'joints':{'position':[0.]*25},
        'feedback':{'position':[0.]*25}, 'odom':{},
        'gamepad':{'connected':True,'digital':[0]*12,'analog':[0.]*6},
        'graph':{'competitors':[],'subscribers':1},
    }.items()}


def main():
    checks=[]
    for args in [('forward',float('nan'),.3),('forward',.13,.3),('left',.31,.3),
                 ('right',.1,1.1),('back',.1,.3),('forward',-.1,.3)]:
        try:validate_command(*args)
        except ValueError:pass
        else:raise AssertionError(args)
    checks.append('reject_nonfinite_out_of_range_and_uncommissioned_commands')
    for direction in ['forward','left','right']:
        g=JogGuard(direction,.1,.3);g.start(10.,snapshot())
        commands=[g.tick(10.+i*.01,snapshot(10.+i*.01)) for i in range(80)]
        assert all(abs(c[0])<=.1 and c[1]==0 and abs(c[2])<=.1 for c in commands)
        assert any(c!=ZERO for c in commands[:30]) and all(c==ZERO for c in commands[31:])
        assert g.finished and not g.fault
    checks.append('forward_left_right_ramp_limits_and_absolute_deadline')
    g=JogGuard('left',.3,1.);g.start(10.,snapshot())
    values=[g.tick(10.+i*.01,snapshot(10.+i*.01)) for i in range(130)]
    assert values[90]==(0.,0.,.3) and all(v==ZERO for v in values[101:])
    checks.append('one_second_turn_still_stops_at_absolute_deadline')
    mutations={
        'mode':lambda s:s['motion'].update(state='pd_stand'),
        'disconnected':lambda s:s['gamepad'].update(connected=False),
        'takeover':lambda s:s['gamepad']['analog'].__setitem__(2,.2),
        'button':lambda s:s['gamepad']['digital'].__setitem__(0,1),
        'head':lambda s:s['joints']['position'].__setitem__(23,.06),
        'waist_target':lambda s:s['feedback']['position'].__setitem__(12,.04),
        'nan':lambda s:s['joints']['position'].__setitem__(1,float('nan')),
        'competitor':lambda s:s['graph'].update(competitors=['other']),
        'missing_receiver':lambda s:s['graph'].update(subscribers=0),
        'invalid_odom':lambda s:s['odom'].update(invalid=True),
    }
    for key in snapshot():
        mutations['stale_'+key]=lambda s,k=key:s[k].update(at=0.)
    for name,change in mutations.items():
        g=JogGuard('forward',.1,.5);g.start(10.,snapshot());s=snapshot(10.01);change(s)
        assert g.tick(10.01,s)==ZERO and g.fault,name
        assert g.tick(10.02,snapshot(10.02))==ZERO,name
        try:g.start(11.,snapshot(11.))
        except ValueError:pass
        else:raise AssertionError('must not rearm')
    checks.append('all_feedback_faults_latch_and_never_auto_resume')
    g=JogGuard('forward',.1,.5);g.start(10.,snapshot());g.interrupted=True
    assert g.tick(10.01,snapshot(10.01))==ZERO and g.fault=='cancelled'
    g=JogGuard('forward',.1,.5);g.start(10.,snapshot())
    assert g.tick(10.1,snapshot(10.1))==ZERO and g.fault=='writer_deadline_missed'
    checks.append('cancellation_and_writer_stall_stop')
    s=snapshot();s['product']='t800pro'
    for k in ['joints','feedback']:s[k]['position']=[0.]*43
    assert not inhibit(s,10.)
    s['joints']['position'][23]=.5
    assert not inhibit(s,10.),'Pro finger must not be interpreted as neck'
    s['joints']['position'][41]=.06
    assert inhibit(s,10.)=='head_or_waist_not_neutral'
    checks.append('pro_43_layout_and_correct_head_indices')
    assert validate_command('forward',.3,.5,True)==(.3,0.,0.)
    for args in [('forward',.951,.5,True),('forward',.3,3.1,True),('left',.3,.5,True)]:
        try:validate_command(*args)
        except ValueError:pass
        else:raise AssertionError(args)
    checks.append('commissioning_explicit_and_bounded_defaults_unchanged')
    for direction in ('forward','left','right'):
        g=JogGuard(direction,.3,2.,calibrate_motion=True)
        g.start(10.,snapshot())
        values=[g.tick(10.+i*.01,snapshot(10.+i*.01)) for i in range(230)]
        assert any(v!=ZERO for v in values[150:195])
        assert all(v==ZERO for v in values[201:]) and not g.fault
    s=snapshot();s['joints']['position'][12]=.078
    assert inhibit(s,10.)=='head_or_waist_not_neutral'
    assert not inhibit(s,10.,commissioning=True)
    g=JogGuard('forward',.3,2.,calibrate_motion=True)
    try:g.start(10.,s)
    except ValueError:pass
    else:raise AssertionError('commissioning preflight must retain strict neutral checks')
    for key,index,value in [('joints',12,.101),('feedback',12,.031),('joints',23,.031)]:
        s=snapshot();s[key]['position'][index]=value
        assert inhibit(s,10.,commissioning=True)=='head_or_waist_not_neutral'
    checks.append('two_second_commissioning_deadline_and_separate_waist_tracking_strict_preflight')
    assert validate_command('forward',.95,3.,calibrate_motion=True)==(.95,0.,0.)
    try:validate_command('forward',.951,3.,calibrate_motion=True)
    except ValueError:pass
    else:raise AssertionError('commissioning speed cap')
    g=JogGuard('forward',.5,3.,calibrate_motion=True);g.start(10.,snapshot())
    values=[g.tick(10.+i*.01,snapshot(10.+i*.01)) for i in range(330)]
    assert values[280]==(.5,0.,0.) and all(v==ZERO for v in values[301:]) and not g.fault
    for direction in ('left','right'):
        try:validate_command(direction,.3,2.1,calibrate_motion=True)
        except ValueError:pass
        else:raise AssertionError('turn commissioning duration must remain <=2s')
    checks.append('three_second_forward_only_commissioning_limit')
    assert validate_command('left',.5,2.,calibrate_turn=True)==(0.,0.,.5)
    assert validate_command('right',.5,2.,calibrate_turn=True)==(0.,0.,-.5)
    for direction,speed,duration,turn in [('left',.5,2.,False),('left',.501,2.,True),
                                         ('right',.5,2.01,True),('forward',.5,2.,True)]:
        try:validate_command(direction,speed,duration,calibrate_turn=turn)
        except ValueError:pass
        else:raise AssertionError('Turn commissioning must be explicit and bounded')
    g=JogGuard('left',.5,2.,calibrate_turn=True);g.start(10.,snapshot())
    values=[g.tick(10.+i*.01,snapshot(10.+i*.01)) for i in range(230)]
    assert values[150]==(0.,0.,.5) and all(v==ZERO for v in values[201:])
    checks.append('separate_turn_commissioning_cap_and_absolute_deadline')
    print(json.dumps({'success':True,'checks':checks,'physical_motion':False}))


if __name__=='__main__':main()
