"""World-frame trace for RViz. Ground truth stays on the display topic."""
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point


def markers(p, deck, trail):
    trail.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2]+.56)))
    result = MarkerArray()
    for i, (kind, center, size, color) in enumerate([
        (Marker.CUBE, (*deck,.20), (1.62,1.34,.40), (.12,.36,.52)),
        (Marker.CYLINDER, (*deck,.41), (1.,1.,.02), (.1,.85,.82)),
        (Marker.SPHERE, (*p[:2],p[2]+.56), (.45,.32,.18), (1.,.55,.15)),
        (Marker.LINE_STRIP, (0,0,0), (.025,0,0), (1.,.65,.2)),
        *[(Marker.CYLINDER,(p[0]+x,p[1]+y,p[2]+.56),(.34,.34,.04),(.65,.72,.8))
          for x in [-.23,.23] for y in [-.23,.23]]
    ]):
        m = Marker(id=i, type=kind, ns='flight')
        m.header.frame_id = 'world'
        m.pose.orientation.w = 1.
        m.pose.position.x,m.pose.position.y,m.pose.position.z = map(float,center)
        m.scale.x,m.scale.y,m.scale.z = map(float,size)
        m.color.r,m.color.g,m.color.b,m.color.a = *color,1.
        if kind == Marker.LINE_STRIP:
            m.points = trail.copy()
        result.markers.append(m)
    return result
