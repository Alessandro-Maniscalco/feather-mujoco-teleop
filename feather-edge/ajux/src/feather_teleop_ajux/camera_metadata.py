"""Versioned calibrated capture records within the RTP metadata budget.

FC01 remains the 172-byte mono robot-camera record. FC02 is an explicit
64-byte, camera-only synchronized side-by-side record. Its dimensions and
intrinsics describe each eye, not the double-width encoded raster.
"""
import math
import struct

PACKET = struct.Struct('<4sIdHHBBBB37f')
STEREO_PACKET = struct.Struct('<4sIdHHBBH10f')


def _lens(values, width, height):
    fx, fy, cx, cy = values
    if (not all(math.isfinite(v) for v in values) or min(fx, fy) <= 0
            or not 0 < cx < width or not 0 < cy < height):
        raise ValueError('Invalid stereo camera intrinsics')
    horizontal = math.degrees(math.atan(cx/fx)+math.atan((width-cx)/fx))
    vertical = math.degrees(math.atan(cy/fy)+math.atan((height-cy)/fy))
    if not 10 < horizontal < 170 or not 10 < vertical < 150:
        raise ValueError('Invalid stereo camera angular coverage')
    return horizontal, vertical


def pack_stereo_preview(frame):
    if (frame.get('source_kind') != 'physical_preview'
            or frame.get('physical_extrinsics_qualified') is not False
            or frame.get('stereo_layout') != 'side_by_side'
            or frame['left']['visible'] or frame['right']['visible']):
        raise ValueError('Stereo preview cannot carry robot registration')
    width, height = frame['width'], frame['height']
    if not 0 < width <= 4096 or not 0 < height <= 4096:
        raise ValueError('Invalid stereo eye dimensions')
    values = [frame['intrinsics'][k] for k in ('fx', 'fy', 'cx', 'cy')]
    values += [frame['right_intrinsics'][k] for k in ('fx', 'fy', 'cx', 'cy')]
    _lens(values[:4], width, height)
    _lens(values[4:8], width, height)
    baseline, uncertainty = frame['stereo_baseline_m'], frame['clock_uncertainty_s']
    if (not all(math.isfinite(v) for v in (baseline, uncertainty, frame['capture_time_s']))
            or not .02 <= baseline <= .3 or not 0 <= uncertainty <= .02):
        raise ValueError('Invalid stereo baseline or source clock')
    return STEREO_PACKET.pack(b'FC02', frame['frame_id'], frame['capture_time_s'],
                              width, height, 1, 1, 0, *values, baseline, uncertainty)


def unpack_stereo_preview(payload, frame_id):
    magic, identity, captured, width, height, layout, preview, reserved, *values = STEREO_PACKET.unpack(payload)
    if (magic != b'FC02' or identity != frame_id or not math.isfinite(captured)
            or not 0 < width <= 4096 or not 0 < height <= 4096
            or (layout, preview, reserved) != (1, 1, 0)):
        raise ValueError('Invalid stereo preview record')
    horizontal, vertical = _lens(values[:4], width, height)
    _lens(values[4:8], width, height)
    baseline, uncertainty = values[8:]
    if not .02 <= baseline <= .3 or not 0 <= uncertainty <= .02:
        raise ValueError('Invalid stereo preview baseline or source clock')
    invisible = dict(position=[0., 0., 0.], rotation_xyzw=[0., 0., 0., 1.],
                     center=[.5, .5], size=[0., 0.], visible=False)
    return dict(frame_id=identity, capture_time_s=captured, width=width, height=height,
                view='robot', source_kind='physical_preview', stereo_layout='side_by_side',
                stereo_baseline_m=baseline, clock_uncertainty_s=uncertainty,
                physical_extrinsics_qualified=False,
                camera=dict(position=[0., 0., 0.], forward=[1., 0., 0.], up=[0., 0., 1.]),
                left=dict(invisible), right=dict(invisible),
                intrinsics=dict(zip(('fx', 'fy', 'cx', 'cy'), values[:4])),
                right_intrinsics=dict(zip(('fx', 'fy', 'cx', 'cy'), values[4:8])),
                fovx_deg=horizontal, fovy_deg=vertical)


def pack_camera(frame):
    if frame.get('stereo_layout') not in (None, 'mono', 'side_by_side'):
        raise ValueError('Unsupported stereo layout')
    if frame.get('stereo_layout') == 'side_by_side':
        return pack_stereo_preview(frame)
    camera = frame['camera']
    values = list(camera['position']) + list(camera['forward']) + list(camera['up'])
    for side in ('left', 'right'):
        hand = frame[side]
        values += list(hand['position']) + list(hand['rotation_xyzw'])
        values += list(hand['center']) + list(hand['size'])
    values += [frame['fovx_deg'], frame['fovy_deg']]
    intrinsics = frame.get('intrinsics') or {}
    has_intrinsics = all(key in intrinsics for key in ('fx', 'fy', 'cx', 'cy'))
    values += [intrinsics.get(key, 0.) for key in ('fx', 'fy', 'cx', 'cy')]
    if len(values) != 37 or not all(math.isfinite(v) for v in values):
        raise ValueError('Invalid camera metadata')
    return PACKET.pack(b'FC01', frame['frame_id'], frame['capture_time_s'],
                       frame['width'], frame['height'], frame['view'] == 'robot',
                       frame['left']['visible'], frame['right']['visible'], has_intrinsics, *values)


def unpack_camera(payload, frame_id):
    if len(payload) == STEREO_PACKET.size:
        return unpack_stereo_preview(payload, frame_id)
    if len(payload) != PACKET.size:
        raise ValueError('Invalid camera metadata length')
    magic, identity, captured, width, height, view, left, right, calibrated, *values = PACKET.unpack(payload)
    if magic != b'FC01' or identity != frame_id or not all(math.isfinite(v) for v in values + [captured]):
        raise ValueError('Invalid camera metadata identity')
    if not 0 < width <= 4096 or not 0 < height <= 4096 or max(view, left, right, calibrated) > 1:
        raise ValueError('Invalid camera metadata dimensions/flags')
    result = dict(frame_id=identity, capture_time_s=captured, width=width, height=height,
                  view='robot' if view else 'overview',
                  camera=dict(position=values[:3], forward=values[3:6], up=values[6:9]))
    for side, start, visible in (('left', 9, left), ('right', 20, right)):
        result[side] = dict(position=values[start:start+3], rotation_xyzw=values[start+3:start+7],
                            center=values[start+7:start+9], size=values[start+9:start+11], visible=bool(visible))
    result.update(fovx_deg=values[31], fovy_deg=values[32])
    if calibrated:
        result['intrinsics'] = dict(zip(('fx', 'fy', 'cx', 'cy'), values[33:37]))
    return result
