"""Visual geometry only. Keep the odometry and LiDAR TF publishers independent."""
import math
from xml.etree import ElementTree as ET


def robot_urdf(hw):
    xs, ys = zip(*hw['footprint'])
    # footprint là vùng an toàn của Nav2 (có dư so với xe thật). Mô hình RViz thu nhỏ
    # model_shrink mét mỗi chiều cho giống thân xe thật; footprint/tránh va chạm không đổi.
    shrink = float(hw.get('model_shrink', .035))
    length = max(xs)-min(xs)-shrink
    width = max(ys)-min(ys)-shrink
    if length <= .05 or width <= .05:
        raise ValueError('model_shrink quá lớn so với footprint')
    cx, cy = (max(xs)+min(xs))/2, (max(ys)+min(ys))/2
    r = hw['wheel_diameter_mm'] / 2000.
    tire = min(.032, width*.17)
    body = width-2*tire-.006
    laser_x, laser_y, laser_z = hw['lidar_pose'][:3]
    robot = ET.Element('robot', name='yahboom_4wd')
    for color, rgb in dict(tire='.055 .070 .095', rim='.68 .78 .85', deck='.035 .27 .45',
                           frame='.10 .15 .20', cyan='.04 .82 .98', yellow='1 .74 .04',
                           white='1 1 1', red='1 .10 .05').items():
        ET.SubElement(ET.SubElement(robot, 'material', name=color), 'color', rgba=rgb+' 1')
    ET.SubElement(robot, 'link', name='base_link')
    links = {}

    def part(name, color, pos, shape, angles=(0, 0, 0)):
        # RViz applies one material to the primitives of a link.
        if color not in links:
            group = 'body_' + color
            links[color] = ET.SubElement(robot, 'link', name=group)
            joint = ET.SubElement(robot, 'joint', name=group+'_mount', type='fixed')
            ET.SubElement(joint, 'parent', link='base_link')
            ET.SubElement(joint, 'child', link=group)
        v = ET.SubElement(links[color], 'visual', name=name)
        ET.SubElement(v, 'origin', xyz=' '.join(map(str, pos)), rpy=' '.join(map(str, angles)))
        g = ET.SubElement(v, 'geometry')
        if len(shape) == 3:
            ET.SubElement(g, 'box', size=' '.join(map(str, shape)))
        else:
            ET.SubElement(g, 'cylinder', radius=str(shape[0]), length=str(shape[1]))
        ET.SubElement(v, 'material', name=color)

    part('base', 'frame', (cx, cy, r+.005), (length, body, .036))
    part('plate', 'deck', (cx, cy, .075), (length-.006, body, .014))
    for i in (-1, 1):
        for j in (-1, 1):
            suffix = ('front' if i>0 else 'rear')+('_left' if j>0 else '_right')
            x, y = cx+i*(length/2-r-.012), cy+j*(width-tire)/2
            part('wheel_'+suffix, 'tire', (x, y, r), (r,tire), (math.pi/2,0,0))
            part('hub_'+suffix, 'rim', (x, y+j*tire*.46, r), (r*.56,tire*.08), (math.pi/2,0,0))
            part('post_'+suffix, 'rim', (x, cy+j*body*.4, .057), (.005,.03))
            part('light_'+suffix, 'white' if i>0 else 'red',
                 (cx+i*(length/2-.009),cy+j*body*.34,.083), (.012,.027,.005))
        part('rail'+str(i),'cyan',(cx,cy+i*(body/2-.004),.083),(length*.78,.006,.003))
        part('chevron'+str(i),'yellow',(cx+length*.331,cy+i*.015,.085),
             (.045,.011,.004),(0,0,-i*.79))
    part('mast','frame',(laser_x,laser_y,(laser_z+.082)/2),(.019,max(.001,laser_z-.082)))
    part('lidar','tire',(laser_x,laser_y,laser_z),(.036,.038))
    part('lidar_ring','cyan',(laser_x,laser_y,laser_z+.020),(.031,.003))
    part('lidar_cap','frame',(laser_x,laser_y,laser_z+.022),(.025,.003))
    return ET.tostring(robot, encoding='unicode')
