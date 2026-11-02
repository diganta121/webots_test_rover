import argparse
from core.coordinates import CoordinateTransform
p=argparse.ArgumentParser()
p.add_argument('--x',type=float,required=True)
p.add_argument('--y',type=float,required=True)
p.add_argument('--config',default='config/coordinates.yaml')
a=p.parse_args()
t=CoordinateTransform.from_yaml(a.config)
wx,wy=t.competition_to_webots(a.x,a.y)
x,y=t.webots_to_competition(wx,wy)
print(f'Competition ({a.x:.3f}, {a.y:.3f}) -> Webots (x={wx:.3f}, y={wy:.3f})')
print(f'Round-trip -> Competition ({x:.3f}, {y:.3f})')
