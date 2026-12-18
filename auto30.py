"""Run on a dedicated ROS 2 fake hardware domain with control and MoveIt already running."""
import csv, os, re, signal, statistics, subprocess, sys, time, math
from pathlib import Path

WEIGHTS = {}
MODES = ('A70', 'BALANCED', 'TCP')
METRICS = 'tcp_m joint_rad duration_s smoothness score rmse_mm max_error_mm tracking_rmse_mm command_rmse_mm max_left_mm max_right_mm sampled_travel_mm length_delta_mm'.split()

def write(path, rows):
    temp = path.with_suffix('.tmp')
    with temp.open('w', newline='') as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader()
        w.writerows(rows)
    temp.replace(path)

def collect(folder, mode, run, success, log):
    data = []
    for file in folder.glob('*_summary.csv'):
        with file.open(newline='') as f:
            data.extend(csv.DictReader(f))
    for pad in ('1','2'):
        matches = [d for d in data if d['component']=='2' and d['pad']==pad]
        plans = re.findall(r'TRIAL_PLAN mode='+mode+' component=2 pad='+pad+r' ([^\n]+)',log)
        steps = re.findall(r'UR3E_AB profile=baseline pad='+pad+r' .*?max_tcp_step_mm=([\d.]+) limit_mm=1\.000',log)
        d = matches[0] if len(matches)==1 else {}
        if len(plans)==1:
            d.update(re.findall(r'(\w+)=([0-9.eE+-]+)',plans[0]))
        if d.get('expected_mm'):
            d['length_delta_mm']=float(d['sampled_travel_mm'])-float(d['expected_mm'])
        valid = (success and len(plans)==len(steps)==1 and d.get('execution_success')=='1'
                 and d.get('data_valid')=='1' and all(math.isfinite(float(d.get(k,'nan'))) for k in METRICS))
        yield dict(mode=mode,run=run,**WEIGHTS,command_ok=int(success),valid=int(valid),
                   max_step_mm=steps[0] if steps else '', **dict(d,pad=pad))

def save(root, rows):
    write(root/'pads.csv',rows)
    stats=[]
    for mode in MODES:
        for pad in ('1','2'):
            group=[r for r in rows if r['mode']==mode and r['pad']==pad]
            if not group: continue
            good=[r for r in group if r['valid']]
            row=dict(mode=mode,pad=pad,**WEIGHTS,attempts=len(group),valid=len(good),valid_pct=100*len(good)/len(group))
            for k in METRICS:
                values=[float(r[k]) for r in good]
                row[k+'_mean']=statistics.mean(values) if values else ''
                row[k+'_sd']=statistics.stdev(values) if len(values)>1 else ''
                row[k+'_max']=max(values) if values else ''
            stats.append(row)
    write(root/'stats.csv',stats)

def resume_rows(source):
    with (source/'pads.csv').open(newline='') as f:
        rows=list(csv.DictReader(f))
    if not rows or len(rows)%2 or len(rows)>=20*len(MODES):
        raise ValueError('No resumable attempts or batch already complete')
    for n,r in enumerate(rows):
        mode,i,pad=MODES[n//20],n//2%10+1,str(n%2+1)
        trial=source/mode/f'run_{i:02}'
        if (r['mode'],r['run'],r['pad'])!=(mode,str(i),pad) or not (trial/'trial.log').is_file():
            raise ValueError('Incomplete or mismatched trial: '+str(trial))
        if r['valid'] not in ('0','1'): raise ValueError('Invalid validity flag')
        r['valid']=int(r['valid'])
    if any((source/'incoming').glob('*.csv')): raise ValueError('Unprocessed CSV in incoming')
    return rows

def archive_interrupted(root, rows):
    # Only modify the newly copied batch. pads.csv defines completed attempts.
    index = len(rows)//2
    trial = root/MODES[index//10]/f'run_{index%10+1:02}'
    if trial.exists():
        dest = root/'interrupted'/f'{trial.parent.name}_{trial.name}_{time.time_ns()}'
        dest.parent.mkdir(exist_ok=True)
        trial.rename(dest)
        print('Archived unfinished attempt:', dest, flush=True)

def batch(root,rows,node,pub,String,rclpy):
    folder=root/'incoming'
    folder.mkdir(exist_ok=True)
    config=root/'objective.txt'
    log=root/(f'resume_{time.time_ns()}.log' if rows else 'server.log')
    env=dict(os.environ,UR3E_OBJECTIVE_FILE=str(config),UR3E_SIM_PROFILE='baseline',RCUTILS_COLORIZED_OUTPUT='0')
    if WEIGHTS:
        env['UR3E_CUSTOM_WEIGHTS']=' '.join(map(str,WEIGHTS.values()))
    with log.open('w') as out,log.open() as stream:
        process=subprocess.Popen(['ros2','launch','ur_onrobot_mtc','pcb_solder.launch.py',
            'execute:=true','pcb_lift:=0.04','measure_weld_error:=true','weld_error_output_dir:='+str(folder)],
            stdout=out,stderr=subprocess.STDOUT,start_new_session=True,env=env)
        def wait(predicate,seconds):
            end=time.monotonic()+seconds
            buf=''
            while time.monotonic()<end:
                if process.poll() is not None: raise RuntimeError(str(log))
                buf+=stream.read()
                for line in buf.splitlines():
                    if any(err in line for err in ('Failed to apply PCB scene collision objects','Refusing to respawn PCB','Failed to initialize dual-arm scene')):
                        raise RuntimeError(line+' -> '+str(log))
                if predicate(buf): return buf
                rclpy.spin_once(node,timeout_sec=0.2)
            raise TimeoutError(str(log))
        def command(cmd):
            if pub.get_subscription_count()!=1: raise RuntimeError('Expected one /robot_command subscriber')
            stream.read()
            pub.publish(String(data=cmd))
            ok='COMMAND SUCCESS: '+cmd
            fail='COMMAND FAILED: '+cmd
            buf=wait(lambda s: ok in s or fail in s,900)
            return ok in buf,buf
        try:
            print('Waiting for MoveIt PCB scene and command server...',flush=True)
            wait(lambda s:'PCB SOLDER SCENE V3 READY' in s and 'READY: run' in s
                 and pub.get_subscription_count()==1,120)
            start=len(rows)//2
            for index in range(start,10*len(MODES)):
                mode = MODES[index//10]
                i = index%10+1
                if i==1 or index==start:
                    (root/mode).mkdir(exist_ok=True)
                    config.write_text(mode+'\n')
                print(mode,i,'/10',flush=True)
                trial=root/mode/f'run_{i:02}'
                trial.mkdir()
                ok,buf=command('solder 2')
                (trial/'trial.log').write_text(buf)
                for file in folder.glob('*.csv'): file.rename(trial/file.name)
                pair=list(collect(trial,mode,i,ok,buf))
                rows.extend(pair)
                save(root,rows)
                print('Valid pads:',sum(r['valid'] for r in pair),flush=True)
                if not ok:
                    print('Failed attempt:',trial,flush=True)
                    print('\n'.join(x for x in buf.splitlines() if 'SOLDER stopped' in x or '[ERROR]' in x)[-1200:],flush=True)
                if ok and any('tcp_m' not in r or r['max_step_mm']=='' or 'data_valid' not in r for r in pair):
                    raise RuntimeError('Check build, profile and CSV: '+str(log))
                reset_ok,reset_log=command('reset')
                (trial/'reset.log').write_text(reset_log)
                if not reset_ok: raise RuntimeError('Reset failed: '+str(log))
        finally:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                process.wait(timeout=45)

def preflight(node, rclpy):
    from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient

    def query(kind, name):
        client = node.create_client(kind, '/controller_manager/'+name)
        try:
            if not client.wait_for_service(timeout_sec=8):
                sys.exit('Missing controller_manager service: '+name)
            future = client.call_async(kind.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=8)
            if not future.done(): sys.exit('Timeout: '+name)
            return future.result()
        finally:
            node.destroy_client(client)

    if node.get_node_names().count('controller_manager') != 1:
        sys.exit('Expected one controller_manager. Check the fake stack and ROS domain.')
    hardware = query(ListHardwareComponents, 'list_hardware_components').component
    if not hardware: sys.exit('Cannot verify fake hardware')
    for h in hardware:
        plugin = getattr(h,'plugin_name','') or getattr(h,'class_type','')
        if plugin not in ('mock_components/GenericSystem','fake_components/GenericSystem',
                          'test_hardware_components/TestSingleJointActuator'):
            sys.exit('Unverified hardware: '+h.name+' '+plugin)
    expected = [side+'_'+kind+'_trajectory_controller' for side in ('left','right')
                for kind in ('joint','finger_width')]
    deadline = time.monotonic()+30
    while True:
        states = {c.name:c.state for c in query(ListControllers,'list_controllers').controller}
        bad = [c+'='+states.get(c,'missing') for c in expected if states.get(c)!='active']
        if not bad: break
        if time.monotonic()>=deadline: sys.exit('Controller check failed: '+', '.join(bad))
        print('Waiting:', ', '.join(bad), flush=True)
        time.sleep(2)
    for c in expected:
        name = '/'+c+'/follow_joint_trajectory'
        action = ActionClient(node, FollowJointTrajectory, name)
        try:
            if not action.wait_for_server(timeout_sec=8): sys.exit('Unavailable action: '+name)
        finally:
            action.destroy()
    print('Fake hardware and 4 controllers ready', flush=True)

def normalize(values):
    total=sum(values)
    if not math.isfinite(total) or total<=0 or min(values)<0:
        raise ValueError('Use finite nonnegative weights with a positive sum')
    return dict(zip(('wG','wq','wT','wA'),(x/total for x in values)))

def main():
    global MODES, WEIGHTS
    import argparse, shutil
    parser=argparse.ArgumentParser()
    parser.add_argument('--fake',action='store_true')
    parser.add_argument('--resume',type=Path,help='Prior batch folder. Restart fake control and MoveIt first.')
    parser.add_argument('--weights',nargs=4,type=float,metavar=('G','q','T','A'),
                        help='Run only 10 attempts with these relative weights')
    args=parser.parse_args()
    if args.resume:
        if args.weights: parser.error('Resume uses saved weights. Omit --weights.')
        saved=args.resume/'weights.txt'
        if saved.exists():
            args.weights=list(map(float,saved.read_text().split()))
            if len(args.weights)!=4: parser.error('Invalid saved weights')
    if args.weights:
        try: WEIGHTS=normalize(args.weights)
        except ValueError as exc: parser.error(str(exc))
        MODES=('CUSTOM',)
        print('10 attempts:',WEIGHTS,flush=True)
    if not args.fake:
        sys.exit('Use --fake only on a dedicated simulation graph')
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node=rclpy.create_node('solder_trials')
    pub=node.create_publisher(String,'/robot_command',10)
    prefix='solder10_' if WEIGHTS else 'solder30_'
    root=Path.home()/time.strftime(prefix+'%Y%m%d_%H%M%S')
    rows=resume_rows(args.resume) if args.resume else []
    try:
        time.sleep(3)
        if pub.get_subscription_count(): sys.exit('Stop existing command server first')
        if 'move_group' not in node.get_node_names(): sys.exit('Start MoveIt in the same ROS domain first')
        preflight(node,rclpy)
        if args.resume:
            shutil.copytree(args.resume,root)
            archive_interrupted(root,rows)
        else:
            root.mkdir()
        if WEIGHTS:
            (root/'weights.txt').write_text(' '.join(map(str,args.weights))+'\n')
        print(root,flush=True)
        batch(root,rows,node,pub,String,rclpy)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    print('Done:',root)
if __name__=='__main__': main()
