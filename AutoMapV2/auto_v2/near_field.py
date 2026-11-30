"""User-authorized, narrowly bounded near-body echo gate. No global scan cutoff."""
import json
import math
from pathlib import Path


class NearBodyEchoGate:
    def __init__(self,config=None):
        self.config=config or {'enabled':False}
        self.enabled=self.config.get('enabled') is True
        if self.enabled:
            self.x=self._limits('x_m',-.18,.22)
            self.y=self._limits('y_m',-.18,.22)
            self.ranges=self._limits('range_m',0.,.10)

    def _limits(self,key,low,high):
        bounds=self.config.get(key)
        if (not isinstance(bounds,list) or len(bounds)!=2 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in bounds)
                or not low<=bounds[0]<bounds[1]<=high):
            raise ValueError('Invalid bounded near-body echo gate: '+key)
        return bounds

    @classmethod
    def from_file(cls,path):
        path=Path(path)
        return cls(json.loads(path.read_text(encoding='utf-8'))) if path.exists() else cls()

    def contains(self,x,y,distance):
        return (self.enabled and self.x[0]<=x<=self.x[1] and self.y[0]<=y<=self.y[1]
                and self.ranges[0]<=distance<=self.ranges[1])
