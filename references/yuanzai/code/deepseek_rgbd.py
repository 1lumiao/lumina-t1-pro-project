"""Same-frame RGB/depth presentation and target surface extraction."""

import base64
import math


def visible_points(cloud, calibration, excluded_classes=None):
    """Return native-image pixels and camera XYZ, retaining the front point per pixel."""
    import numpy as np
    fields = {field.name: field for field in cloud.fields}
    formats = {7: 'f4', 8: 'f8'}
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [('>' if cloud.is_bigendian else '<') + formats[fields[a].datatype]
                                  for a in ('x', 'y', 'z')],
                      'offsets': [fields[a].offset for a in ('x', 'y', 'z')],
                      'itemsize': cloud.point_step})
    records = np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=bytes(cloud.data),
                         strides=(cloud.row_step, cloud.point_step))
    points = np.stack([records[a].ravel() for a in ('x', 'y', 'z')], axis=1).astype(float)
    if excluded_classes and 'cls' in fields and fields['cls'].datatype == 2:
        labels = np.ndarray((cloud.height, cloud.width), dtype=np.uint8, buffer=bytes(cloud.data),
                            offset=fields['cls'].offset, strides=(cloud.row_step, cloud.point_step)).ravel()
        points = points[~np.isin(labels, excluded_classes)]
    rotation = np.asarray(calibration.get('cloud_to_camera_rotation', [1, 0, 0, 0, 1, 0, 0, 0, 1])).reshape(3, 3)
    translation = np.asarray(calibration.get('cloud_to_camera_translation_m', [0, 0, 0]))
    points = points @ rotation.T + translation
    points = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
    width, height = calibration['image_width'], calibration['image_height']
    u = np.floor(calibration['fx'] * points[:, 0] / points[:, 2] + calibration['cx']).astype(int)
    v = np.floor(calibration['fy'] * points[:, 1] / points[:, 2] + calibration['cy']).astype(int)
    inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    u, v, points = u[inside], v[inside], points[inside]
    order = np.argsort(points[:, 2], kind='stable')
    _, first = np.unique((v * width + u)[order], return_index=True)
    selected = order[first]
    return u[selected], v[selected], points[selected]


def native_region(region, rotation_degrees):
    if len(region) != 4 or not all(type(v) in (int, float) and math.isfinite(v) for v in region):
        raise ValueError('目标区域应为四个归一化坐标')
    left, top, right, bottom = region
    if not 0 <= left < right <= 1 or not 0 <= top < bottom <= 1:
        raise ValueError('目标区域应为[left,top,right,bottom]，范围0至1')
    if rotation_degrees == 180:
        return [1 - right, 1 - bottom, 1 - left, 1 - top]
    if rotation_degrees != 0:
        raise ValueError('当前显示旋转支持0或180度')
    return list(region)


def make_pair(encoded_rgb, cloud, calibration, rotation_degrees=0, depth_max_m=5.0):
    """Both images use the same pixels/rotation; the color bar has a fixed metric scale."""
    import cv2
    import numpy as np
    rgb = cv2.imdecode(np.frombuffer(encoded_rgb, dtype=np.uint8), cv2.IMREAD_COLOR)
    u, v, points = visible_points(cloud, calibration)
    depth = np.zeros(rgb.shape[:2], dtype=np.uint8)
    depth[v, u] = (np.clip(points[:, 2] / depth_max_m, 0, 1) * 255).astype(np.uint8)
    colors = cv2.applyColorMap(depth, cv2.COLORMAP_TURBO)
    overlay = rgb.copy()
    overlay[v, u] = (.45 * rgb[v, u] + .55 * colors[v, u]).astype(np.uint8)
    if rotation_degrees == 180:
        rgb, overlay = cv2.rotate(rgb, cv2.ROTATE_180), cv2.rotate(overlay, cv2.ROTATE_180)
    elif rotation_degrees != 0:
        raise ValueError('当前显示旋转支持0或180度')
    # Keep the image extent unchanged so normalized boxes map to the same RGB pixels.
    width = overlay.shape[1]
    bar_width = min(180, width - 12)
    ramp = np.tile(np.linspace(0, 255, bar_width, dtype=np.uint8), (10, 1))
    overlay[22:32, 6:6 + bar_width] = cv2.applyColorMap(ramp, cv2.COLORMAP_TURBO)
    cv2.putText(overlay, 'optical Z: 0 - %.1f m' % depth_max_m, (6, 16),
                cv2.FONT_HERSHEY_SIMPLEX, .4, (255, 255, 255), 1)

    def jpeg(image):
        success, data = cv2.imencode('.jpg', image)
        if not success:
            raise ValueError('RGB/深度叠加图编码失败')
        return base64.b64encode(data).decode()

    return {'jpeg_base64': jpeg(rgb), 'depth_overlay_base64': jpeg(overlay),
            'display_rotation_degrees': rotation_degrees,
            'depth_color_legend': {'quantity': 'camera optical Z', 'unit': 'm',
                                   'colormap': 'OpenCV TURBO', 'min': 0, 'max': depth_max_m,
                                   'note': 'Only colored point pixels carry depth; background RGB is not depth. Values above max saturate.'},
            'projected_point_count': len(points)}


def target_surface(cloud, calibration, region, image, rotation_degrees=0, excluded_classes=None):
    """Select the dominant depth cluster in a tight object-surface box."""
    import numpy as np
    box = native_region(region, rotation_degrees)
    u, v, points = visible_points(cloud, calibration, excluded_classes)
    width, height = image['width'], image['height']
    mask = ((u >= box[0] * width) & (u < box[2] * width)
            & (v >= box[1] * height) & (v < box[3] * height))
    points = points[mask]
    if not len(points):
        raise ValueError('目标框内没有深度点，请在目标实心表面重新选框')
    # A depth mode avoids taking a median halfway between the chair and its background.
    bins = np.floor(points[:, 2] / .10).astype(int)
    identifiers, counts = np.unique(bins, return_counts=True)
    histogram = dict(zip(identifiers.tolist(), counts.tolist()))
    peak = max(histogram, key=lambda value: histogram.get(value - 1, 0) + histogram[value] + histogram.get(value + 1, 0))
    selected = points[np.abs(bins - peak) <= 1]
    center = np.median(selected, axis=0)
    return {'available': True, 'region_normalized': list(region), 'native_region': box,
            'xyz_m': center.tolist(), 'frame_id': calibration.get('camera_frame', cloud.header.frame_id),
            'stamp_sec': image['stamp_sec'], 'range_m': float(np.linalg.norm(center)),
            'optical_depth_m': float(center[2]), 'selected_points': len(selected),
            'region_points': len(points), 'method': 'dominant_10cm_depth_cluster',
            'excluded_semantic_classes': excluded_classes or [],
            'measurement_scope': 'visible_surface_in_model_selected_rectangle'}


def image_parts(image, text):
    """Shared two-image payload for navigation and ordinary visual tools."""
    import json
    parts = [{'type': 'text', 'text': text},
             {'type': 'image_url', 'image_url': {'url': 'data:image/jpeg;base64,' + image['jpeg_base64']}}]
    if image.get('depth_overlay_base64'):
        parts.extend([{'type': 'text', 'text': '同帧、同方向RGB点云叠加图。色标：' + json.dumps(
            image['depth_color_legend'], ensure_ascii=False)},
                      {'type': 'image_url', 'image_url': {'url': 'data:image/jpeg;base64,' + image['depth_overlay_base64']}}])
    if image.get('target_reference_base64'):
        parts.extend([{'type':'text','text':'锁定目标参考图（历史图，不是当前视角）：请在当前画面找回同一个物体，不要替换成别的椅子。'},
            {'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+image['target_reference_base64']}}])
    for view in image.get('auxiliary_views',[]):
        parts.extend([{'type':'text','text':'辅助传感器视图（独立像素坐标，不可套到主右目测距框）：'+json.dumps(
            {k:v for k,v in view.items() if k!='jpeg_base64'},ensure_ascii=False)},
            {'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+view['jpeg_base64']}}])
    return parts


def coordinate_grid_pair(image):
    """Give the visual model explicit normalized rulers on both same-frame images."""
    import cv2
    import numpy as np
    result = dict(image)
    for key in ('jpeg_base64', 'depth_overlay_base64'):
        if not image.get(key):
            continue
        rgb = cv2.imdecode(np.frombuffer(base64.b64decode(image[key]), dtype=np.uint8), cv2.IMREAD_COLOR)
        h,w = rgb.shape[:2]
        grid = rgb.copy()
        for i in range(1,10):
            x,y = round(i*w/10),round(i*h/10)
            cv2.line(grid,(x,0),(x,h-1),(230,230,230),1)
            cv2.line(grid,(0,y),(w-1,y),(230,230,230),1)
        rgb=cv2.addWeighted(rgb,.7,grid,.3,0)
        for i in range(1,10):
            for point in ((round(i*w/10)+2,15),(2,round(i*h/10)-3)):
                cv2.putText(rgb,str(i/10),point,cv2.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),3)
                cv2.putText(rgb,str(i/10),point,cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
        ok, data=cv2.imencode('.jpg',rgb)
        if not ok:raise ValueError('坐标参考图编码失败')
        result[key]=base64.b64encode(data).decode()
    return result


def target_reference_crop(image, region):
    import cv2
    import numpy as np
    rgb=cv2.imdecode(np.frombuffer(base64.b64decode(image['jpeg_base64']),dtype=np.uint8),cv2.IMREAD_COLOR)
    h,w=rgb.shape[:2]
    left,top,right,bottom=native_region(region,0)
    pad_x=max((right-left)*.8,.035);pad_y=max((bottom-top)*1.5,.08)
    crop=rgb[max(0,int((top-pad_y)*h)):min(h,math.ceil((bottom+pad_y)*h)),
             max(0,int((left-pad_x)*w)):min(w,math.ceil((right+pad_x)*w))]
    ok,data=cv2.imencode('.jpg',crop)
    if not ok:raise ValueError('目标参考图编码失败')
    return base64.b64encode(data).decode()
