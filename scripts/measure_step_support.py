"""Measure the largest upward bearing-face band of approved STEP meshes.
Offline tool: run in the CAD environment with VTK and numpy installed.
"""
import json
from pathlib import Path
import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy

root=Path(__file__).resolve().parents[1]
folder=root/'ros2_ws/src/jar_gazebo/models/jar_robot/meshes/cad'
result={}
for state in ('lowered','raised'):
    reader=vtk.vtkSTLReader()
    reader.SetFileName(str(folder/state/'solid_042.stl'));reader.Update()
    mesh=reader.GetOutput()
    vertices=vtk_to_numpy(mesh.GetPoints().GetData()).astype(float)
    faces=vtk_to_numpy(mesh.GetPolys().GetConnectivityArray()).reshape(-1,3)
    triangles=vertices[faces]
    normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    areas=np.linalg.norm(normals,axis=1)/2
    centers=triangles.mean(axis=1)
    upward=np.flatnonzero(normals[:,2]>.99*np.linalg.norm(normals,axis=1))
    ordered=upward[np.argsort(centers[upward,2])]
    bands=np.split(ordered,np.flatnonzero(np.diff(centers[ordered,2])>.002)+1)
    band=max(bands,key=lambda indices:areas[indices].sum())
    result[state]=dict(area_m2=float(areas[band].sum()),
        area_centroid_m=((centers[band]*areas[band,None]).sum(axis=0)/areas[band].sum()).tolist(),
        bounds_m=[triangles[band].reshape(-1,3).min(axis=0).tolist(),triangles[band].reshape(-1,3).max(axis=0).tolist()])
result['method']='Solid 042, upward triangle normals within acos(.99) of +Z; largest area band separated by >2 mm vertical gaps; raised tabs excluded'
result['simulation']='Approved kinematic surrogate translates the platform vertically; <=1 mm horizontal CAD-state discrepancy is reserved in support margin'
print(json.dumps(result,indent=2))
