"""Small, deterministic Collada assets for Gazebo. No third-party dependencies."""
import math
from pathlib import Path
import xml.etree.ElementTree as E


def hollow_tubes(path, centers, radius, bore, length, sides=12):
    """Batch open tubes along X into one mesh, with real bores and flat normals."""
    vertices, normals = [], []

    def triangle(a, b, c):
        u = [b[i]-a[i] for i in range(3)]
        v = [c[i]-a[i] for i in range(3)]
        n = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
        size = math.sqrt(sum(x*x for x in n))
        for p in [a,b,c]:
            vertices.extend(p); normals.extend(x/size for x in n)

    def quad(a,b,c,d):
        triangle(a,b,c); triangle(a,c,d)

    for cy,cz in centers:
        def p(x,r,i):
            angle=2*math.pi*i/sides
            return (x,cy+r*math.cos(angle),cz+r*math.sin(angle))
        for i in range(sides):
            j=i+1
            quad(p(-length/2,radius,i),p(-length/2,radius,j),p(length/2,radius,j),p(length/2,radius,i))
            quad(p(-length/2,bore,j),p(-length/2,bore,i),p(length/2,bore,i),p(length/2,bore,j))
            quad(p(length/2,bore,i),p(length/2,radius,i),p(length/2,radius,j),p(length/2,bore,j))
            quad(p(-length/2,bore,j),p(-length/2,radius,j),p(-length/2,radius,i),p(-length/2,bore,i))
    root=E.Element('COLLADA',xmlns='http://www.collada.org/2005/11/COLLADASchema',version='1.4.1')
    asset=E.SubElement(root,'asset')
    E.SubElement(asset,'created').text='2026-09-09T00:00:00Z'
    E.SubElement(asset,'modified').text='2026-09-09T00:00:00Z'
    E.SubElement(asset,'unit',name='meter',meter='1')
    E.SubElement(asset,'up_axis').text='Z_UP'
    mesh=E.SubElement(E.SubElement(E.SubElement(root,'library_geometries'),'geometry',id='tubes'),'mesh')
    for name,values in [('positions',vertices),('normals',normals)]:
        source=E.SubElement(mesh,'source',id=name)
        E.SubElement(source,'float_array',id=name+'-array',count=str(len(values))).text=' '.join(f'{v:.6f}' for v in values)
        accessor=E.SubElement(E.SubElement(source,'technique_common'),'accessor',source='#'+name+'-array',count=str(len(values)//3),stride='3')
        for axis in 'XYZ': E.SubElement(accessor,'param',name=axis,type='float')
    vs=E.SubElement(mesh,'vertices',id='vertices');E.SubElement(vs,'input',semantic='POSITION',source='#positions')
    tris=E.SubElement(mesh,'triangles',count=str(len(vertices)//9))
    E.SubElement(tris,'input',semantic='VERTEX',source='#vertices',offset='0')
    E.SubElement(tris,'input',semantic='NORMAL',source='#normals',offset='1')
    E.SubElement(tris,'p').text=' '.join(f'{i} {i}' for i in range(len(vertices)//3))
    scenes=E.SubElement(root,'library_visual_scenes');scene=E.SubElement(scenes,'visual_scene',id='scene')
    E.SubElement(E.SubElement(scene,'node',id='mesh'),'instance_geometry',url='#tubes')
    E.SubElement(E.SubElement(root,'scene'),'instance_visual_scene',url='#scene')
    E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
    return len(vertices)//9


def _xml_id(value):
    """Return a deterministic, XML-id-safe stem for one Collada asset."""
    value = ''.join(ch if ch.isalnum() or ch in '._-' else '_' for ch in str(value))
    if not value or value[0].isdigit():
        value = 'mesh_' + value
    return value


def triangle_mesh(path, triangles, mesh_id=None):
    """Write many already-transformed triangles as one deterministic DAE mesh."""
    mesh_id = _xml_id(mesh_id or Path(path).stem)
    vertices, normals = [], []
    for a, b, c in triangles:
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ]
        size = math.sqrt(sum(x * x for x in n)) or 1.0
        for point in (a, b, c):
            vertices.extend(point)
            normals.extend(x / size for x in n)
    root = E.Element(
        'COLLADA',
        xmlns='http://www.collada.org/2005/11/COLLADASchema',
        version='1.4.1',
    )
    asset = E.SubElement(root, 'asset')
    E.SubElement(asset, 'created').text = '2026-09-10T00:00:00Z'
    E.SubElement(asset, 'modified').text = '2026-09-10T00:00:00Z'
    E.SubElement(asset, 'unit', name='meter', meter='1')
    E.SubElement(asset, 'up_axis').text = 'Z_UP'
    geometry_id = mesh_id + '_geometry'
    scene_id = mesh_id + '_visual_scene'
    node_id = mesh_id + '_node'
    mesh = E.SubElement(
        E.SubElement(
            E.SubElement(root, 'library_geometries'),
            'geometry', id=geometry_id),
        'mesh',
    )
    for name, values in [('positions', vertices), ('normals', normals)]:
        source_name = mesh_id + '_' + name
        source = E.SubElement(mesh, 'source', id=source_name)
        E.SubElement(
            source, 'float_array', id=name + '-array',
            count=str(len(values)),
        ).text = ' '.join(f'{value:.5f}' for value in values)
        accessor = E.SubElement(
            E.SubElement(source, 'technique_common'),
            'accessor', source='#' + name + '-array',
            count=str(len(values) // 3), stride='3',
        )
        for axis in 'XYZ':
            E.SubElement(accessor, 'param', name=axis, type='float')
    vertices_node = E.SubElement(mesh, 'vertices', id=mesh_id + '_vertices')
    E.SubElement(
        vertices_node, 'input', semantic='POSITION', source='#' + mesh_id + '_positions')
    tris = E.SubElement(
        mesh, 'triangles', count=str(len(vertices) // 9))
    E.SubElement(
        tris, 'input', semantic='VERTEX', source='#' + mesh_id + '_vertices', offset='0')
    E.SubElement(
        tris, 'input', semantic='NORMAL', source='#' + mesh_id + '_normals', offset='1')
    E.SubElement(tris, 'p').text = ' '.join(
        f'{i} {i}' for i in range(len(vertices) // 3))
    scenes = E.SubElement(root, 'library_visual_scenes')
    scene = E.SubElement(scenes, 'visual_scene', id=scene_id)
    E.SubElement(
        E.SubElement(scene, 'node', id=node_id),
        'instance_geometry', url='#' + geometry_id,
    )
    E.SubElement(
        E.SubElement(root, 'scene'),
        'instance_visual_scene', url='#' + scene_id,
    )
    E.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    return len(triangles)


def generate(directory):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    counts={}
    for name,nx,nz,r,length in [('core_bundle',12,10,.055,1.2),('shelf_bundle',9,3,.065,1.8)]:
        centers=[((i-(nx-1)/2)*2.02*r+(j%2)*.35*r,(j-(nz-1)/2)*1.85*r) for j in range(nz) for i in range(nx)]
        counts[name]=hollow_tubes(directory/(name+'.dae'),centers,r,r*.76,length,sides=10)
    counts['paper_roll']=hollow_tubes(directory/'paper_roll.dae',[(0,0)],1,.065,1,sides=40)
    counts['single_core']=hollow_tubes(directory/'single_core.dae',[(0,0)],.065,.05,2,sides=12)
    return counts
