"""Capacity regression, eviction/dedup and exported color/coordinates; no ROS."""
import json
from pathlib import Path
import tempfile
import time
import numpy as np
from embuddy_mapping.voxel_store import VoxelStore
from embuddy_mapping.mapping_worker import MappingWorker


def main():
    started=time.monotonic()
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        n=1100123
        i=np.arange(n,dtype=np.int64)
        xyz=np.column_stack((i%151,(i//151)%151,i//(151*151))).astype(np.float32)*.081
        xyz-=6.123
        rgb=(i%0xffffff).astype(np.uint32)
        store=VoxelStore(root/'tiles',cache_mb=1,preview_points=1000)
        for begin in range(0,n,20000):store.add(xyz[begin:begin+20000],rgb[begin:begin+20000])
        assert store.count==n,(store.count,n)
        # Revisit evicted tiles: no duplicate points, first colors retained.
        store.add(xyz[::-1],np.zeros(n,dtype=np.uint32))
        assert store.count==n
        assert len(store.preview())<=1000
        store.export(root/'map.pcd')
        data=(root/'map.pcd').read_bytes().split(b'DATA binary\n',1)[1]
        actual=np.frombuffer(data,dtype='<f4').reshape(-1,4)
        keys=np.lexsort((actual[:,2],actual[:,1],actual[:,0]));ref=np.lexsort((xyz[:,2],xyz[:,1],xyz[:,0]))
        assert np.array_equal(actual[keys,:3],xyz[ref])
        assert np.array_equal(actual[keys,3].view('<u4'),rgb[ref])
        assert store.cache_bytes<=store.cache_budget+20*1000000
        worker=MappingWorker(root/'worker',{'voxel_size':.04,'cache_mb':1,'preview_points':1000})
        try:
            for begin in range(0,100000,10000):worker.add(xyz[begin:begin+10000],rgb[begin:begin+10000])
            assert worker.checkpoint()
            result=worker.finish()
            assert result['voxels']==100000 and result['frames']==10
        finally:worker.close()
        broken=root/'broken';(broken/'voxel_tiles').mkdir(parents=True)
        worker=MappingWorker(broken,{'voxel_size':.04,'cache_mb':1,'preview_points':1000})
        # Simulate an initialization/storage failure with IPC data still queued.
        for _ in range(8):worker.incoming.put_nowait(('cloud',xyz[:10000],rgb[:10000]))
        deadline=time.monotonic()+15
        while 'error' not in worker.poll() and time.monotonic()<deadline:time.sleep(.02)
        assert 'error' in worker.latest
        try:worker.close()
        except RuntimeError:pass
        else:raise AssertionError('Worker storage failure must propagate')
        assert not worker.process.is_alive()
        result={'success':True,'points':n,'preview_points':len(store.preview()),'tiles':len(store.index),
                'checks':['beyond_old_million_limit','negative_coordinates','revisit_after_eviction','first_color_preserved',
                          'pcd_exact_coordinates_and_count','bounded_preview_and_cache','worker_ordered_final_save',
                          'storage_failure_propagates_and_ipc_shutdown_does_not_hang'],
                'elapsed_sec':round(time.monotonic()-started,2),'motion_commands':False}
        print(json.dumps(result),flush=True)


if __name__=='__main__':main()
