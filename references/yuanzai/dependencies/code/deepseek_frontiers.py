"""Choose reachable known-free viewpoints beside unknown map boundaries."""
import math
import numpy as np


def frontier_viewpoints(grid,pose,radius=.25,limit=6):
    import cv2
    info=grid['info'];w,h=info['width'],info['height'];res=info['resolution']
    if pose['frame_id']!=grid['frame_id']:raise ValueError('探索地图与定位坐标系不一致')
    data=np.asarray(grid['data'],dtype=np.int16).reshape(h,w)
    origin=info['origin'];a=origin['yaw'];c,s=math.cos(a),math.sin(a)
    dx,dy=pose['x']-origin['x'],pose['y']-origin['y']
    rx,ry=int(math.floor((c*dx+s*dy)/res)),int(math.floor((-s*dx+c*dy)/res))
    free=(data==0).astype(np.uint8)
    cells=math.ceil(radius/res);yy,xx=np.ogrid[-cells:cells+1,-cells:cells+1]
    kernel=((xx*res)**2+(yy*res)**2<=radius**2+1e-9).astype(np.uint8)
    safe=cv2.erode(free,kernel,borderType=cv2.BORDER_CONSTANT,borderValue=0)
    if not (0<=rx<w and 0<=ry<h and safe[ry,rx]):
        return {'frontiers':[],'reason':'机身占地尚未落在已观测的可通行区域内，先在原地重新观察，不生成平移目标'}
    _,labels=cv2.connectedComponents(safe,connectivity=4)
    reachable=labels==labels[ry,rx]
    unknown=(data<0).astype(np.uint8)
    neighbor=cv2.dilate(unknown,np.array([[0,1,0],[1,1,1],[0,1,0]],dtype=np.uint8))
    frontier=(free.astype(bool)&neighbor.astype(bool)).astype(np.uint8)
    count,components=cv2.connectedComponents(frontier,connectivity=8)
    values=[]
    sizes=np.bincount(components.ravel())
    for label in sorted(range(1,count),key=lambda i:sizes[i],reverse=True)[:24]:
        fy,fx=np.nonzero(components==label)
        if len(fx)*res<.3:continue
        # Goals stay behind the unknown boundary with a complete known-free footprint.
        distance=cv2.distanceTransform((components!=label).astype(np.uint8),cv2.DIST_L2,5)*res
        candidates=reachable & (distance<=.9) & (distance>=radius)
        cy,cx=np.nonzero(candidates)
        if not len(cx):continue
        scores=(cx-rx)**2+(cy-ry)**2+(distance[cy,cx]/res)**2
        index=int(np.argmin(scores));gx,gy=int(cx[index]),int(cy[index])
        local_x,local_y=(gx+.5)*res,(gy+.5)*res
        x,y=origin['x']+c*local_x-s*local_y,origin['y']+s*local_x+c*local_y
        ux,uy=(float(fx.mean())+.5)*res,(float(fy.mean())+.5)*res
        tx,ty=origin['x']+c*ux-s*uy,origin['y']+s*ux+c*uy
        if math.hypot(x-pose['x'],y-pose['y'])<.25:continue
        values.append({'id':'%.2f:%.2f'%(x,y),'frame_id':grid['frame_id'],'x':x,'y':y,
            'yaw':math.atan2(ty-y,tx-x),'frontier_length_m':len(fx)*res,
            'distance_m':math.hypot(x-pose['x'],y-pose['y']),
            'footprint_radius_m':radius,'source':'connected known-free map cells beside unknown frontier'})
    values.sort(key=lambda v:v['distance_m']-.15*v['frontier_length_m'])
    return {'frontiers':values[:limit],'reason':None if values else '当前可达自由区域没有新的未知边界视点，请转向观察或结束探索'}
