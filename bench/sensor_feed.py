"""Read-only dashboard feed. Only the separately invoked --board CLI opens USB."""
import argparse
import json
import math
from datetime import datetime, timezone
from pathlib import Path
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from live.agg_host import AggHost
from live.sensors import identify, accel_read, temperature
from live.transactions import spi

BASE = ROOT/'sim_build'/'bench-sensors'


def stamp():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def empty():
    return dict(status='idle',source=None,started_at=None,updated_at=None,count=0,temperature_count=0,
                errors=0,detail='No physical acquisition has been started.',samples=[])


def view(base=BASE):
    path = base/'current.json'
    try:
        age = time.time()-path.stat().st_mtime
        result = json.loads(path.read_bytes())
        if result['status']=='recording' and not -1 <= age <= 4:
            result.update(status='stale',detail='No recent acquisition update. These are previous readings.')
        return result
    except FileNotFoundError:
        return empty()
    except (OSError,ValueError,KeyError):
        return dict(empty(),status='failed',errors=1,detail='Unreadable sensor record')


def guard(host):
    if host.id()!=b'AGG1' or host.read(0xf0,4)!=b'AGG1':
        raise RuntimeError('Not the expected aggregator')
    if any(host.read(0x10,6)) or host.read(0x30,1)!=b'\0':
        raise RuntimeError('Require fresh reset, disabled ports and idle slot')
    try:
        host.write(0x0f,[0xa5])
        if host.read(0x40,9)!=b'B14\x01'+bytes(5):
            raise RuntimeError('B14 v1 fixture absent, busy or reporting errors')
    finally:
        host.write(0x0f,[0])
    return identify(host)


def collect(host, duration, period, emit, clock=time.monotonic, sleep=time.sleep, on_start=None):
    # Deliberately host-paced, not a measurement of autonomous scheduler rate.
    # Each device transfer, ACK and bit time is implemented by the DUT.
    guard(host)
    old = accel_read(host,0x2d,1)[0]
    if old & 3:
        raise RuntimeError('Expected ADXL362 standby; existing sensor configuration left alone')
    def power(mode):
        spi(bytes([0x0a,0x2d,mode]),half=25).run(host)
        if accel_read(host,0x2d,1)!=bytes([mode]):
            raise RuntimeError('POWER_CTL readback mismatch')
    try:
        power(old|2)
        sleep(0.1)
        if on_start is not None:
            on_start()
        start=deadline=next_temp=clock()
        while deadline-start<duration:
            sleep(max(0,deadline-clock()))
            if clock()-start>=duration:
                break
            xyz=accel_read(host,0x0e,6)
            t=clock()-start
            axes=[int.from_bytes(xyz[i:i+2],'little',signed=True) for i in (0,2,4)]
            if len(xyz)!=6 or not all(-2048<=v<=2047 for v in axes):
                raise ValueError('Invalid ADXL362 axis data')
            temp=None
            if clock()>=next_temp:
                temp=temperature(host)
                next_temp=clock()+0.5
            emit(dict(t=round(t,6),x=axes[0],y=axes[1],z=axes[2],temp_c=temp))
            # Skip missed periods instead of counting catch-up reads as fresh.
            deadline=start+max(round((deadline-start)/period)+1,math.floor((clock()-start)/period)+1)*period
    finally:
        power(old)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board',action='store_true',help='only after checking wiring and volatile image')
    parser.add_argument('--seconds',type=int,default=60)
    parser.add_argument('--hz',type=int,default=4)
    args=parser.parse_args()
    if not args.board or not 1<=args.seconds<=3600 or not 1<=args.hz<=10:
        parser.error('explicit --board, 1..3600 seconds and 1..10 Hz required')
    from live.usb import USB
    BASE.mkdir(parents=True,exist_ok=True)
    path=BASE/(uuid.uuid4().hex+'.jsonl')
    status=empty()
    def save():
        status['updated_at']=stamp()
        temp=path.with_suffix('.tmp')
        temp.write_text(json.dumps(status,allow_nan=False),encoding='utf8')
        temp.replace(BASE/'current.json')
    with path.open('x',encoding='utf8') as output:
        def emit(row):
            line=json.dumps(row,allow_nan=False)
            print(line,file=output,flush=True)
            print(line,flush=True)
            status.update(status='recording',source='board',detail='Host-paced readings; axes in raw counts.')
            status['samples']=(status['samples']+[row])[-300:]
            status['count']+=1
            status['temperature_count']+=int(row['temp_c'] is not None)
            save()
        with USB() as link:
            status.update(detail='Checking fixture and sensor identities')
            save()
            try:
                collect(AggHost(link),args.seconds,1/args.hz,emit,
                        on_start=lambda:status.update(started_at=stamp()))
                if not status['count']:
                    raise RuntimeError('No valid readings')
                status.update(status='stopped',detail='Finished; accelerometer standby restored.')
            except BaseException as e:
                status.update(status='failed',errors=1,detail=f'{type(e).__name__}: {e}')
                raise
            finally:
                save()
    print('Physical samples:',path)


if __name__=='__main__':
    main()
