import bpy,numpy as np
allv=[]
for o in bpy.context.scene.objects:
 if o.type!='MESH':continue
 m=o.data
 m.calc_loop_triangles()
 v=np.array([tuple(o.matrix_world@x.co) for x in m.vertices])
 f=np.array([x.vertices[:] for x in m.loop_triangles])
 p=v[f]
 c=np.frombuffer(bytes.fromhex(o.active_material.name.split()[-1]),dtype='u1')/255
 n=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]);n/=np.maximum(1e-9,np.linalg.norm(n,axis=1)[:,None])
 if o.name.startswith('电池'):
    assert np.allclose(np.ptp(v,axis=0),[21.35,70.8,21.36],atol=.1)
 allv.append(np.c_[p.reshape(-1,3),n.repeat(3,axis=0),np.tile(c,(len(f)*3,1)),np.full(len(f)*3,int(o.name.startswith('螺旋')))])
z=np.vstack(allv).astype('f')
print(z.shape,z.min(0),z.max(0))
np.save('logs/r6_mesh.npy',z)
