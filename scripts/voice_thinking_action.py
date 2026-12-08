"""Run the existing gesture once; SIGINT keeps ROS alive for neutral/mode cleanup."""
import signal
import sys
import argparse,json,pathlib,time
import rclpy
from rclpy.signals import SignalHandlerOptions
import tour_guide_gestures as gestures

original_init=rclpy.init
def init_without_shutdown_on_interrupt(*args,**kwargs):
    kwargs['signal_handler_options']=SignalHandlerOptions.NO
    return original_init(*args,**kwargs)

def interrupt(*args):raise KeyboardInterrupt()

if __name__=='__main__':
    rclpy.init=init_without_shutdown_on_interrupt
    signal.signal(signal.SIGINT,interrupt)
    # SIGTERM retains immediate termination for manual takeover, not fresh robot commands.
    parser=argparse.ArgumentParser();parser.add_argument('--gate');args=parser.parse_args()
    action='thinking'
    try:
        if args.gate:
            gate=pathlib.Path(args.gate);deadline=time.monotonic()+92
            print(f'[QA_GESTURE] action code prewarmed at={time.monotonic():.3f}; no ROS publishers yet',flush=True)
            while not gate.exists():
                if time.monotonic()>deadline:raise RuntimeError('Prepared gesture expired')
                time.sleep(.01)
            action=json.loads(gate.read_text())['action']
        from voice_thinking import GESTURES
        if action not in GESTURES:raise ValueError('Unsupported QA gesture')
        fn=dict((key,fn) for key,_,fn in gestures.TOUR_ACTIONS)[action]
        rclpy.init();ctrl=gestures.TourGestureController(gestures.VoiceSpeaker(enabled=False))
        try:
            ctrl.wait_ready()
            print(f'[QA_GESTURE] first pose requested action={action} at={time.monotonic():.3f}',flush=True)
            fn(ctrl)  # Existing trajectory once; skip the redundant initial neutral pose.
        finally:
            if not ctrl.is_neutral:gestures.action_neutral(ctrl,duration=.8,force=True)
            ctrl.switch_mode('rl_basic');ctrl.destroy_node()
            if rclpy.ok():rclpy.shutdown()
    except KeyboardInterrupt:pass  # Cancellation before the gate performs no robot action.
