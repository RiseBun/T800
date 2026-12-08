"""Read and verify saved floor maps without loading ROS or a viewer."""
import hashlib,json
import numpy as np
import yaml
from PIL import Image


def load_grid(directory):
    config=yaml.safe_load((directory/'map.yaml').read_text())
    pixels=np.flipud(np.asarray(Image.open(directory/config['image']).convert('L')))
    occupancy=(255-pixels.astype(float))/255
    grid=np.full(pixels.shape,-1,dtype=np.int8)
    grid[occupancy < config['free_thresh']]=0
    grid[occupancy > config['occupied_thresh']]=100
    return config,grid


def verify_bundle(directory,bundle):
    config=yaml.safe_load((directory/'map.yaml').read_text())
    pixels=np.flipud(np.asarray(Image.open(directory/config['image']).convert('L')))
    version=hashlib.sha256(pixels.tobytes()+json.dumps(config,sort_keys=True).encode()).hexdigest()[:16]
    if version!=bundle['map_version']:
        raise ValueError('二维地图图像或坐标配置已改变，与地图版本不匹配')
