from math import sin, cos, pi, isclose
import xml.etree.ElementTree as ET


def quaternion(r, p, y):
    a,b,c = cos(r/2),cos(p/2),cos(y/2)
    d,e,f = sin(r/2),sin(p/2),sin(y/2)
    return d*b*c-a*e*f, a*e*c+d*b*f, a*b*f-d*e*c, a*b*c+d*e*f


def check_model(path):
    """Verify every fixed transform used by the sensor -> TCP conversion."""
    root = ET.parse(path).getroot()
    for side, sign in [('left',1),('right',-1)]:
        for parent,child,expected in [
            ('link7','tool_link',(0,0,.0987,sign*pi/2,0,0)),
            ('tool_link','ft_sensor_link',(0,-sign*.0072,0,-sign*pi/2,0,0)),
            ('link7','tool0',(0,0,.2087,0,0,-pi/2))]:
            name = side+'_'+child
            joints = [j for j in root.findall('joint') if j.find('child') is not None
                      and j.find('child').get('link')==name]
            if len(joints)!=1 or joints[0].get('type')!='fixed' or (
                    joints[0].find('parent').get('link')!=side+'_'+parent):
                raise ValueError('Invalid chain '+name)
            o = joints[0].find('origin')
            actual = list(map(float,(o.get('xyz')+' '+o.get('rpy')).split()))
            if len(actual)!=6 or not all(isclose(x,y,abs_tol=1.e-7)
                                        for x,y in zip(actual,expected)):
                raise ValueError('Check tool extrinsics '+name)
