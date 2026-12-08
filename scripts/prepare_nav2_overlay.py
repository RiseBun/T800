"""Create a private Nav2 extraction without modifying installed system packages.

Run explicitly on the robot. This prepares dependencies, never launches nodes.
The private environment must not be sourced by factory or workstation services.
"""
import argparse,hashlib,json,re,subprocess
from pathlib import Path


PACKAGES=['ros-humble-nav2-map-server','ros-humble-nav2-planner','ros-humble-nav2-controller',
    'ros-humble-nav2-smac-planner','ros-humble-nav2-regulated-pure-pursuit-controller',
    'ros-humble-nav2-bt-navigator','ros-humble-nav2-behaviors','ros-humble-nav2-msgs']


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    root=a.output.resolve();root.mkdir(parents=True,exist_ok=False);debs=root/'debs';debs.mkdir();prefix=root/'root';prefix.mkdir()
    before=subprocess.check_output(['dpkg-query','-W','-f=${binary:Package} ${Version}\n'])
    plan=subprocess.run(['apt-get','-s','--no-install-recommends','install']+PACKAGES,capture_output=True,text=True,check=True).stdout
    (root/'apt_plan.txt').write_text(plan);packages=[]
    for line in plan.splitlines():
        if line.startswith('Remv '):raise RuntimeError('Dependency resolver requested package removal')
        if not line.startswith('Inst '):continue
        name=line.split()[1];version=re.search(r'\((\S+)',line)
        if not re.fullmatch(r'[a-z0-9+.-]+(?::arm64)?',name) or not version:raise RuntimeError('Unexpected apt plan line')
        packages.append(name+'='+version.group(1))
    if not packages:raise RuntimeError('No extraction candidates: use existing installed runtime or specify a clean dependency environment')
    result=subprocess.run(['apt-get','-o','Acquire::Retries=1','-o','Acquire::http::Timeout=20','download']+packages,cwd=debs,capture_output=True,text=True,timeout=300)
    (root/'download.log').write_text(result.stdout+'\n'+result.stderr)
    if result.returncode:raise RuntimeError('Dependency download failed; see download.log')
    for package in sorted(debs.glob('*.deb')):subprocess.run(['dpkg-deb','-x',str(package),str(prefix)],check=True,timeout=30)
    if before!=subprocess.check_output(['dpkg-query','-W','-f=${binary:Package} ${Version}\n']):raise RuntimeError('Installed package inventory changed during preparation')
    libraries=sorted({str(f.parent) for f in prefix.rglob('*.so*') if f.is_file()})
    # Shell literals are constrained; generated paths are data, never executable.
    import shlex
    ros=prefix/'opt/ros/humble'
    def prepend(variable,paths):return 'export '+variable+'='+shlex.quote(':'.join(map(str,paths)))+'${'+variable+':+:$'+variable+'}\n'
    environment='# Isolated Nav2 only; source factory/base ROS first.\n'
    environment+=prepend('AMENT_PREFIX_PATH',[ros])+prepend('CMAKE_PREFIX_PATH',[ros])+prepend('LD_LIBRARY_PATH',libraries)
    environment+=prepend('PYTHONPATH',[ros/'local/lib/python3.10/dist-packages',ros/'lib/python3.10/site-packages'])
    (root/'env.sh').write_text(environment)
    manifest={'scope':'Private extracted Nav2; no system install, no service integration','packages':packages,
        'installed_inventory_sha256':hashlib.sha256(before).hexdigest(),'files':{str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in debs.glob('*.deb')}}
    (root/'manifest.json').write_text(json.dumps(manifest,indent=2));print(json.dumps({'success':True,'output':str(root),'system_packages_unchanged':True,'motion_commands':False}))


if __name__=='__main__':main()
