# -*- coding: mbcs -*-
from part import *
from material import *
from section import *
from assembly import *
from step import *
from interaction import *
from load import *
from mesh import *
from optimization import *
from job import *
from sketch import *
from visualization import *
from connectorBehavior import *

# param1=height, param2=width1, param3=number of stiffener
# param4=half of width2, param5=dome height, param6=spacing

geo = lambda:0
geo.param1=float(8000)
geo.param2=float(20000)
geo.param3=float(7)
geo.param4=float(12000)
geo.param5=float(4000)
geo.param6=float(800)
geo.param7=int(3)

# param1=box wdith, param2=box thick, param3=WF height
# param4=WF width, param5=WF flange width, param6=WF web width
# param7=stiffnener thick, param8=pipe width, param9=pipe thick
# param10=rebar diameter

sec = lambda:0
sec.param1=float(550)
sec.param2=float(15)
sec.param3=float(600)
sec.param4=float(300)
sec.param5=float(15)
sec.param6=float(15)
sec.param7=float(15)
sec.param8=float(80)
sec.param9=float(10)
sec.param10=float(15)

R1=geo.param4-sec.param4/2
R2=geo.param5
R3=R1-sec.param3
R4=R2-sec.param3
recx1=[R1]
recy1=[0]
recx2=[R3]
recy2=[0]
distance=0
idx=1
for i in range(1,1570):
    teta=tan(float(i)/float(1000))
    dx1=(1/((1/(R1**2))+(teta**2)/(R2**2)))**0.5
    dy1=dx1*teta
    dx2=(1/((1/(R3**2))+(teta**2)/(R4**2)))**0.5
    dy2=dx2*teta
    distance=((dx1-recx1[idx-1])**2+(dy1-recy1[idx-1])**2)**0.5
    if distance>geo.param6 or i==1569:
        recx1.append(dx1)
        recy1.append(dy1)
        recx2.append(dx2)
        recy2.append(dy2)
        idx+=1

recx1[-1]=float(0)
recx2[-1]=float(0)
recy1[-1]=geo.param5
recy2[-1]=geo.param5-sec.param3

#Create jnl file using coordinate
session.journalOptions.setValues(replayGeometry=COORDINATE, recoverGeometry=COORDINATE)

#Create Part 1 Box Column
mdb.models['Model-1'].ConstrainedSketch(name='__profile__', sheetSize=1000.0)
mdb.models['Model-1'].sketches['__profile__'].rectangle(point1=(-sec.param1/2, sec.param1/2), 
    point2=(sec.param1/2, -sec.param1/2))
mdb.models['Model-1'].sketches['__profile__'].rectangle(point1=(geo.param2-sec.param1/2, sec.param1/2), 
    point2=(geo.param2+sec.param1/2, -sec.param1/2))
mdb.models['Model-1'].Part(dimensionality=THREE_D, name='Part-1', type=
    DEFORMABLE_BODY)
mdb.models['Model-1'].parts['Part-1'].BaseShellExtrude(depth=geo.param1, sketch=
    mdb.models['Model-1'].sketches['__profile__'])
del mdb.models['Model-1'].sketches['__profile__']

#Extrude I beam
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((-sec.param1/2,0,0)))
edge1=mdb.models['Model-1'].parts['Part-1'].edges.findAt(((-sec.param1/2,-sec.param1/2,sec.param1/2)))

mdb.models['Model-1'].ConstrainedSketch(gridSpacing=400, name='__profile__', 
    sheetSize=16000, transform=
    mdb.models['Model-1'].parts['Part-1'].MakeSketchTransform(
    sketchPlane=face1, 
    sketchPlaneSide=SIDE2, 
    sketchUpEdge=edge1, 
    sketchOrientation=RIGHT, origin=(sec.param1/2, 0.0, float(geo.param1/2))))

mdb.models['Model-1'].parts['Part-1'].projectReferencesOntoSketch(filter=
    COPLANAR_EDGES, sketch=mdb.models['Model-1'].sketches['__profile__'])
mdb.models['Model-1'].sketches['__profile__'].Line(point1=(-float(sec.param4/2), 
    float(geo.param1/2)), point2=(float(sec.param4/2), float(geo.param1/2)))
mdb.models['Model-1'].sketches['__profile__'].Line(point1=(0, 
    float(geo.param1/2)), point2=(0, float(geo.param1/2)-sec.param3))
mdb.models['Model-1'].sketches['__profile__'].Line(point1=(-float(sec.param4/2), 
    float(geo.param1/2)-sec.param3), point2=(float(sec.param4/2), float(geo.param1/2)-sec.param3))

mdb.models['Model-1'].parts['Part-1'].ShellExtrude(depth=geo.param2+sec.param1, 
    flipExtrudeDirection=ON, sketch=
    mdb.models['Model-1'].sketches['__profile__'], sketchOrientation=RIGHT, 
    sketchPlane=face1, 
    sketchPlaneSide=SIDE2, sketchUpEdge=
    edge1)
del mdb.models['Model-1'].sketches['__profile__']

#Create Datumplane
spacing=[i*geo.param2/geo.param3 for i in range(0,int(geo.param3+1))]
spacing.pop(0)
spacing.pop(-1)
spacing.append(-sec.param1/2)
spacing.append(sec.param1/2)
spacing.append(geo.param2-sec.param1/2)
spacing.append(geo.param2+sec.param1/2)
spacing.sort()

Datumlist=[]
for i in spacing:
    Datumlist.append(mdb.models['Model-1'].parts['Part-1'].DatumPlaneByPrincipalPlane(offset=i, principalPlane=YZPLANE))

#Create Partition based on Datumplane
for i in range(2,len(Datumlist)-2):
    face0=mdb.models['Model-1'].parts['Part-1'].faces.getByBoundingBox(-sec.param1/2,-sec.param1/2,0,geo.param2+sec.param1/2,sec.param1/2,geo.param1)
    mdb.models['Model-1'].parts['Part-1'].PartitionFaceByDatumPlane(datumPlane=
        mdb.models['Model-1'].parts['Part-1'].datums[Datumlist[i].id], faces=face0)

#Extrude Stiffener 1
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((sec.param1,0,geo.param1-sec.param3/2)))
edge1=mdb.models['Model-1'].parts['Part-1'].edges.findAt(((geo.param2-sec.param1/2,0,geo.param1-sec.param3/2)))

mdb.models['Model-1'].ConstrainedSketch(gridSpacing=100, name='__profile__', 
    sheetSize=16000, transform=
    mdb.models['Model-1'].parts['Part-1'].MakeSketchTransform(
    sketchPlane=face1, 
    sketchPlaneSide=SIDE2, 
    sketchUpEdge=edge1, 
    sketchOrientation=RIGHT, origin=(0.0, 0.0, 0.0)))

mdb.models['Model-1'].parts['Part-1'].projectReferencesOntoSketch(filter=
    COPLANAR_EDGES, sketch=mdb.models['Model-1'].sketches['__profile__'])

for i in range(2,len(Datumlist)-2):
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(spacing[i],-geo.param1), point2=(spacing[i],-geo.param1+sec.param3))

mdb.models['Model-1'].parts['Part-1'].ShellExtrude(depth=sec.param4/2, 
    flipExtrudeDirection=OFF, sketch=
    mdb.models['Model-1'].sketches['__profile__'], sketchOrientation=RIGHT, 
    sketchPlane=face1, 
    sketchPlaneSide=SIDE2, sketchUpEdge=
    edge1)
del mdb.models['Model-1'].sketches['__profile__']

#Extrude Stiffener 2
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((sec.param1,0,geo.param1-sec.param3/2)))
edge1=mdb.models['Model-1'].parts['Part-1'].edges.findAt(((geo.param2-sec.param1/2,0,geo.param1-sec.param3/2)))

mdb.models['Model-1'].ConstrainedSketch(gridSpacing=100, name='__profile__', 
    sheetSize=16000, transform=
    mdb.models['Model-1'].parts['Part-1'].MakeSketchTransform(
    sketchPlane=face1, 
    sketchPlaneSide=SIDE2, 
    sketchUpEdge=edge1, 
    sketchOrientation=RIGHT, origin=(0.0, 0.0, 0.0)))

mdb.models['Model-1'].parts['Part-1'].projectReferencesOntoSketch(filter=
    COPLANAR_EDGES, sketch=mdb.models['Model-1'].sketches['__profile__'])

for i in range(2,len(Datumlist)-2):
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(spacing[i],-geo.param1), point2=(spacing[i],-geo.param1+sec.param3))

mdb.models['Model-1'].parts['Part-1'].ShellExtrude(depth=sec.param4/2, 
    flipExtrudeDirection=ON, sketch=
    mdb.models['Model-1'].sketches['__profile__'], sketchOrientation=RIGHT, 
    sketchPlane=face1, 
    sketchPlaneSide=SIDE2, sketchUpEdge=
    edge1)
del mdb.models['Model-1'].sketches['__profile__']

# Create Part 2 Space Beam
mdb.models['Model-1'].ConstrainedSketch(name='__profile__', sheetSize=1000.0)

for i in range(1,len(recx1)):
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(recx1[i-1], recy1[i-1]), point2=(recx1[i], recy1[i]))

for i in range(1,len(recx2)):
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(recx2[i-1], recy2[i-1]), point2=(recx2[i], recy2[i]))

for i in range(0,len(recx2)-1):
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(recx1[i], recy1[i]), point2=(recx2[i], recy2[i]))

for i in range(0,len(recx2)-1):
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(recx1[i+1], recy1[i+1]), point2=(recx2[i], recy2[i]))

recverty=[0]
dummy1=0
while abs(dummy1)<geo.param1-geo.param5:
    if (geo.param1-geo.param5)-abs(dummy1)>geo.param6:
        dummy2=geo.param6
        dummy1=dummy1-geo.param6
    else:
        dummy2=((geo.param1-geo.param5)-abs(dummy1))
        dummy1=dummy1-((geo.param1-geo.param5)-abs(dummy1))
    recverty.append(dummy1)
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(R1, dummy1), point2=(R3, dummy1))
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(R1, dummy1), point2=(R1, dummy1+dummy2))
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(R3, dummy1), point2=(R3, dummy1+dummy2))
    mdb.models['Model-1'].sketches['__profile__'].Line(point1=(R3, dummy1), point2=(R1, dummy1+dummy2))

mdb.models['Model-1'].Part(dimensionality=THREE_D, name='Part-2', type=DEFORMABLE_BODY)
mdb.models['Model-1'].parts['Part-2'].BaseWire(sketch=mdb.models['Model-1'].sketches['__profile__'])
del mdb.models['Model-1'].sketches['__profile__']

# Create Part 3 Beam
mdb.models['Model-1'].ConstrainedSketch(name='__profile__', sheetSize=1000.0)
mdb.models['Model-1'].sketches['__profile__'].Line(point1=(sec.param1/2, 0), point2=(geo.param2-sec.param1/2, 0))
mdb.models['Model-1'].Part(dimensionality=THREE_D, name='Part-3', type=DEFORMABLE_BODY)
mdb.models['Model-1'].parts['Part-3'].BaseWire(sketch=mdb.models['Model-1'].sketches['__profile__'])
del mdb.models['Model-1'].sketches['__profile__']

# Create Part 4 Beam
mdb.models['Model-1'].ConstrainedSketch(name='__profile__', sheetSize=1000.0)
mdb.models['Model-1'].sketches['__profile__'].Line(point1=(-sec.param1/2, 0), point2=(sec.param1/2, 0))
mdb.models['Model-1'].Part(dimensionality=THREE_D, name='Part-4', type=DEFORMABLE_BODY)
mdb.models['Model-1'].parts['Part-4'].BaseWire(sketch=mdb.models['Model-1'].sketches['__profile__'])
del mdb.models['Model-1'].sketches['__profile__']

# Material Definition
mdb.models['Model-1'].Material(name='Material-1')
mdb.models['Model-1'].materials['Material-1'].Density(table=((7.85e-09, ), ))
mdb.models['Model-1'].materials['Material-1'].Elastic(table=((200000.0, 0.2), 
    ))

# Section Definition
mdb.models['Model-1'].HomogeneousShellSection(idealization=NO_IDEALIZATION, 
    integrationRule=SIMPSON, material='Material-1', name='Section-1', 
    nodalThicknessField='', numIntPts=5, poissonDefinition=DEFAULT, 
    preIntegrate=OFF, temperature=GRADIENT, thickness=sec.param2, thicknessField='', 
    thicknessModulus=None, thicknessType=UNIFORM, useDensity=OFF)
mdb.models['Model-1'].HomogeneousShellSection(idealization=NO_IDEALIZATION, 
    integrationRule=SIMPSON, material='Material-1', name='Section-2', 
    nodalThicknessField='', numIntPts=5, poissonDefinition=DEFAULT, 
    preIntegrate=OFF, temperature=GRADIENT, thickness=sec.param5, thicknessField='', 
    thicknessModulus=None, thicknessType=UNIFORM, useDensity=OFF)
mdb.models['Model-1'].HomogeneousShellSection(idealization=NO_IDEALIZATION, 
    integrationRule=SIMPSON, material='Material-1', name='Section-3', 
    nodalThicknessField='', numIntPts=5, poissonDefinition=DEFAULT, 
    preIntegrate=OFF, temperature=GRADIENT, thickness=sec.param6, thicknessField='', 
    thicknessModulus=None, thicknessType=UNIFORM, useDensity=OFF)
mdb.models['Model-1'].HomogeneousShellSection(idealization=NO_IDEALIZATION, 
    integrationRule=SIMPSON, material='Material-1', name='Section-4', 
    nodalThicknessField='', numIntPts=5, poissonDefinition=DEFAULT, 
    preIntegrate=OFF, temperature=GRADIENT, thickness=sec.param7, thicknessField='', 
    thicknessModulus=None, thicknessType=UNIFORM, useDensity=OFF)

mdb.models['Model-1'].PipeProfile(name='Profile-1', r=sec.param8, t=sec.param9)
mdb.models['Model-1'].BeamSection(consistentMassMatrix=False, integration=
    DURING_ANALYSIS, material='Material-1', name='Section-5', poissonRatio=0.0, 
    profile='Profile-1', temperatureVar=LINEAR)
mdb.models['Model-1'].CircularProfile(name='Profile-2', r=sec.param10)
mdb.models['Model-1'].BeamSection(consistentMassMatrix=False, integration=
    DURING_ANALYSIS, material='Material-1', name='Section-6', poissonRatio=0.0, 
    profile='Profile-2', temperatureVar=LINEAR)

#Section Assignment
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((sec.param1/2, 0.0, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face1), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((-sec.param1/2, 0.0, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face1), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((0.0, sec.param1/2, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face1), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((0.0, -sec.param1/2, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face1), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)

face2=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((geo.param2+sec.param1/2, 0.0, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face2), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)
face1=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((geo.param2-sec.param1/2, 0.0, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face1), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)
face2=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((geo.param2, sec.param1/2, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face2), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)
face2=mdb.models['Model-1'].parts['Part-1'].faces.findAt(((geo.param2, -sec.param1/2, 0.0), ), )
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face2), sectionName='Section-1', thicknessAssignment=
    FROM_SECTION)

face3=mdb.models['Model-1'].parts['Part-1'].faces.getByBoundingBox(-sec.param1/2,0,geo.param1-sec.param3,geo.param2+sec.param1/2,0,geo.param1)
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face3), sectionName='Section-2', thicknessAssignment=
    FROM_SECTION)
face4=mdb.models['Model-1'].parts['Part-1'].faces.getByBoundingBox(-sec.param1/2,-sec.param4/2,geo.param1,geo.param2+sec.param1/2,sec.param4/2,geo.param1)
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face4), sectionName='Section-3', thicknessAssignment=
    FROM_SECTION)
face5=mdb.models['Model-1'].parts['Part-1'].faces.getByBoundingBox(-sec.param1/2,-sec.param4/2,geo.param1-sec.param3,geo.param2+sec.param1/2,sec.param4/2,geo.param1-sec.param3)
mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    faces=face5), sectionName='Section-3', thicknessAssignment=
    FROM_SECTION)

for i in range(2,len(Datumlist)-2):
    face6=mdb.models['Model-1'].parts['Part-1'].faces.getByBoundingBox(spacing[i],-sec.param4/2,geo.param1-sec.param3,spacing[i],sec.param4/2,geo.param1)
    mdb.models['Model-1'].parts['Part-1'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        faces=face6), sectionName='Section-4', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recx1)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((recx1[i]/2+recx1[i+1]/2, recy1[i]/2+recy1[i+1]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-5', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recx2)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((recx2[i]/2+recx2[i+1]/2, recy2[i]/2+recy2[i+1]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-5', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recx2)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((recx1[i]/2+recx2[i]/2, recy1[i]/2+recy2[i]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-6', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recx2)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((recx2[i]/2+recx1[i+1]/2, recy2[i]/2+recy1[i+1]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-6', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recverty)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((R1, recverty[i]/2+recverty[i+1]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-5', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recverty)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((R3, recverty[i]/2+recverty[i+1]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-5', thicknessAssignment=
        FROM_SECTION)

for i in range(1,len(recverty)):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((R1/2+R3/2, recverty[i], 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-6', thicknessAssignment=
        FROM_SECTION)

for i in range(0,len(recverty)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-2'].edges.findAt(((R1/2+R3/2, recverty[i]/2+recverty[i+1]/2, 0.0), ), )
    mdb.models['Model-1'].parts['Part-2'].SectionAssignment(offset=0.0, 
        offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
        edges=beamEdge), sectionName='Section-6', thicknessAssignment=
        FROM_SECTION)

beamEdge=mdb.models['Model-1'].parts['Part-3'].edges.findAt(((geo.param2/2, 0.0, 0.0), ), )
mdb.models['Model-1'].parts['Part-3'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    edges=beamEdge), sectionName='Section-6', thicknessAssignment=
    FROM_SECTION)

beamEdge=mdb.models['Model-1'].parts['Part-4'].edges.findAt(((0.0, 0.0, 0.0), ), )
mdb.models['Model-1'].parts['Part-4'].SectionAssignment(offset=0.0, 
    offsetField='', offsetType=MIDDLE_SURFACE, region=Region(
    edges=beamEdge), sectionName='Section-6', thicknessAssignment=
    FROM_SECTION)

#Assembly
mdb.models['Model-1'].rootAssembly.DatumCsysByDefault(CARTESIAN)
mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-1-1', 
    part=mdb.models['Model-1'].parts['Part-1'])

Listinstance=[mdb.models['Model-1'].rootAssembly.instances['Part-1-1']]
for i in range(0,len(spacing)):
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-2-%sa'%i, 
        part=mdb.models['Model-1'].parts['Part-2'])
    mdb.models['Model-1'].rootAssembly.rotate(angle=90.0, axisDirection=(100.0, 
        0.0, 0.0), axisPoint=(R1-sec.param3, -geo.param1+geo.param5, 0.0), instanceList=('Part-2-%sa'%i, ))
    mdb.models['Model-1'].rootAssembly.rotate(angle=-90.0, axisDirection=(0.0, 0.0, 
        -100.0), axisPoint=(0.0, -geo.param1+geo.param5, geo.param1), instanceList=('Part-2-%sa'%i, ))
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-2-%sa'%i, ), 
        vector=(spacing[i], geo.param1-geo.param5+sec.param4/2, 0))
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-2-%sa'%i])

for i in range(0,len(spacing)):
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-2-%sb'%i, 
        part=mdb.models['Model-1'].parts['Part-2'])
    mdb.models['Model-1'].rootAssembly.rotate(angle=90.0, axisDirection=(100.0, 
        0.0, 0.0), axisPoint=(R1-sec.param3, -geo.param1+geo.param5, 0.0), instanceList=('Part-2-%sb'%i, ))
    mdb.models['Model-1'].rootAssembly.rotate(angle=-90.0, axisDirection=(0.0, 0.0, 
        -100.0), axisPoint=(0.0, -geo.param1+geo.param5, geo.param1), instanceList=('Part-2-%sb'%i, ))
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-2-%sb'%i, ), 
        vector=(spacing[i], geo.param1-geo.param5+sec.param4/2, 0))
    mdb.models['Model-1'].rootAssembly.rotate(angle=180, axisDirection=(0.0, 0.0, 
        -100.0), axisPoint=(spacing[i], 0.0, geo.param1), instanceList=('Part-2-%sb'%i, ))
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-2-%sb'%i])

recpurlinx=[]
recpurliny=[]
for i in range(0,len(recx1)-1):
    if i*geo.param7<len(recx1) and abs(recx1[i*geo.param7]+sec.param4/2)>sec.param1/2:
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-3-%sa'%i, 
            part=mdb.models['Model-1'].parts['Part-3'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-3-%sa'%i, ), 
            vector=(0, recx1[i*geo.param7]+sec.param4/2, recy1[i*geo.param7]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-3-%sb'%i, 
            part=mdb.models['Model-1'].parts['Part-3'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-3-%sb'%i, ), 
            vector=(0, -recx1[i*geo.param7]-sec.param4/2, recy1[i*geo.param7]+(geo.param1-geo.param5)))
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-3-%sa'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-3-%sb'%i])
        recpurlinx.append(recx1[i*geo.param7]+sec.param4/2)
        recpurliny.append(recy1[i*geo.param7]+(geo.param1-geo.param5))

for i in range(0,len(recx1)-1):
    if recx1[i]>sec.param1/2:
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sa'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sa'%i, ), 
            vector=(0, recx1[i]+sec.param4/2, recy1[i]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sb'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sb'%i, ), 
            vector=(0, -recx1[i]-sec.param4/2, recy1[i]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sc'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sc'%i, ), 
            vector=(geo.param2, recx1[i]+sec.param4/2, recy1[i]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sd'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sd'%i, ), 
            vector=(geo.param2, -recx1[i]-sec.param4/2, recy1[i]+(geo.param1-geo.param5)))
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sa'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sb'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sc'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sd'%i])

for i in range(0,len(recx2)-1):
    if recx2[i]>sec.param1/2:
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%se'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%se'%i, ), 
            vector=(0, recx2[i]+sec.param4/2, recy2[i]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sf'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sf'%i, ), 
            vector=(0, -recx2[i]-sec.param4/2, recy2[i]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sg'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sg'%i, ), 
            vector=(geo.param2, recx2[i]+sec.param4/2, recy2[i]+(geo.param1-geo.param5)))
        mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sh'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
        mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sh'%i, ), 
            vector=(geo.param2, -recx2[i]-sec.param4/2, recy2[i]+(geo.param1-geo.param5)))
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%se'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sf'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sg'%i])
        Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sh'%i])

for i in range(1,len(recverty)):
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sw1'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sw1'%i, ), 
        vector=(0, R1+sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sx1'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sx1'%i, ), 
        vector=(0, R3+sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sy1'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sy1'%i, ), 
        vector=(0, -R1-sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sz1'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sz1'%i, ), 
        vector=(0, -R3-sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sw1'%i])
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sx1'%i])
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sy1'%i])
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sz1'%i])

for i in range(1,len(recverty)):
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sw2'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sw2'%i, ), 
        vector=(geo.param2, R1+sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sx2'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sx2'%i, ), 
        vector=(geo.param2, R3+sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sy2'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sy2'%i, ), 
        vector=(geo.param2, -R1-sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    mdb.models['Model-1'].rootAssembly.Instance(dependent=ON, name='Part-4-%sz2'%i, 
            part=mdb.models['Model-1'].parts['Part-4'])
    mdb.models['Model-1'].rootAssembly.translate(instanceList=('Part-4-%sz2'%i, ), 
        vector=(geo.param2, -R3-sec.param4/2, recverty[i]+(geo.param1-geo.param5)))
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sw2'%i])
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sx2'%i])
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sy2'%i])
    Listinstance.append(mdb.models['Model-1'].rootAssembly.instances['Part-4-%sz2'%i])

mdb.models['Model-1'].rootAssembly.InstanceFromBooleanMerge(domain=GEOMETRY, 
    instances=tuple(Listinstance), name='Part-5', 
    originalInstances=SUPPRESS)

# Mesh Assignment
for i in range(0,len(spacing)):
    beamEdge=mdb.models['Model-1'].parts['Part-5'].edges.getByBoundingBox(spacing[i],sec.param4/2,0,spacing[i],geo.param4,geo.param1)
    mdb.models['Model-1'].parts['Part-5'].setElementType(elemTypes=(ElemType(
        elemCode=B32, elemLibrary=STANDARD), ), regions=(beamEdge,))

for i in range(0,len(spacing)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-5'].edges.getByBoundingBox(spacing[i],sec.param1/2,0,spacing[i+1],geo.param4,geo.param1)
    mdb.models['Model-1'].parts['Part-5'].setElementType(elemTypes=(ElemType(
        elemCode=B32, elemLibrary=STANDARD), ), regions=(beamEdge,))

for i in range(0,len(spacing)):
    beamEdge=mdb.models['Model-1'].parts['Part-5'].edges.getByBoundingBox(spacing[i],-geo.param4,0,spacing[i],-sec.param4/2,geo.param1)
    mdb.models['Model-1'].parts['Part-5'].setElementType(elemTypes=(ElemType(
        elemCode=B32, elemLibrary=STANDARD), ), regions=(beamEdge,))

for i in range(0,len(spacing)-1):
    beamEdge=mdb.models['Model-1'].parts['Part-5'].edges.getByBoundingBox(spacing[i],-geo.param4,0,spacing[i+1],-sec.param1/2,geo.param1)
    mdb.models['Model-1'].parts['Part-5'].setElementType(elemTypes=(ElemType(
        elemCode=B32, elemLibrary=STANDARD), ), regions=(beamEdge,))

# Assign and generate mesh size
mdb.models['Model-1'].parts['Part-5'].seedPart(deviationFactor=0.1, 
    minSizeFactor=0.1, size=50.0)
mdb.models['Model-1'].parts['Part-5'].generateMesh()

# Create Boundary Condition
for i in range(0,len(spacing)):
    vertice1=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].vertices.findAt(
        ((spacing[i], geo.param4, 0), ), )
    mdb.models['Model-1'].EncastreBC(createStepName='Initial', localCsys=None, 
        name='RBC-%sa'%i, region=Region(vertices=vertice1))
    vertice1=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].vertices.findAt(
        ((spacing[i], geo.param4-sec.param3, 0), ), )
    mdb.models['Model-1'].EncastreBC(createStepName='Initial', localCsys=None, 
        name='RBC-%sb'%i, region=Region(vertices=vertice1))

for i in range(0,len(spacing)):
    vertice1=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].vertices.findAt(
        ((spacing[i], -geo.param4, 0), ), )
    mdb.models['Model-1'].EncastreBC(createStepName='Initial', localCsys=None, 
        name='LBC-%sa'%i, region=Region(vertices=vertice1))
    vertice1=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].vertices.findAt(
        ((spacing[i], -geo.param4+sec.param3, 0), ), )
    mdb.models['Model-1'].EncastreBC(createStepName='Initial', localCsys=None, 
        name='LBC-%sb'%i, region=Region(vertices=vertice1))

edge1=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].edges.getByBoundingBox(-sec.param1/2,-sec.param1/2,0,sec.param1/2,sec.param1/2,0)
vertice1=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].vertices.getByBoundingBox(-sec.param1/2,-sec.param1/2,0,sec.param1/2,sec.param1/2,0)
mdb.models['Model-1'].EncastreBC(createStepName='Initial', localCsys=None, 
    name='MBC-1', region=Region(edges=edge1, vertices=vertice1))
edge2=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].edges.getByBoundingBox(geo.param2-sec.param1/2,-sec.param1/2,0,geo.param2+sec.param1/2,sec.param1/2,0)
vertice2=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].vertices.getByBoundingBox(geo.param2-sec.param1/2,-sec.param1/2,0,geo.param2+sec.param1/2,sec.param1/2,0)
mdb.models['Model-1'].EncastreBC(createStepName='Initial', localCsys=None, 
    name='MBC-2', region=Region(edges=edge2, vertices=vertice2))

#Assigning Beam Orientation on Part-5
for i in range(0,len(spacing)):
    beamEdge=mdb.models['Model-1'].parts['Part-5'].edges.getByBoundingBox(spacing[i],sec.param4/2,0,spacing[i],geo.param4,geo.param1)
    mdb.models['Model-1'].parts['Part-5'].assignBeamSectionOrientation(method=
        N1_COSINES, n1=(1.0, 0.0, 0.0), region=Region(edges=beamEdge))

for i in range(0,len(spacing)):
    beamEdge=mdb.models['Model-1'].parts['Part-5'].edges.getByBoundingBox(spacing[i],-geo.param4,0,spacing[i],-sec.param4/2,geo.param1)
    mdb.models['Model-1'].parts['Part-5'].assignBeamSectionOrientation(method=
        N1_COSINES, n1=(1.0, 0.0, 0.0), region=Region(edges=beamEdge))

# Create Step
mdb.models['Model-1'].StaticStep(maxNumInc=10000, minInc=1e-10, name='Step-1', 
    nlgeom=ON, previous='Initial')

# Assign Load
face4A=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].faces.getByBoundingBox(sec.param1/2,-sec.param4/2,geo.param1,geo.param2-sec.param1/2,sec.param4/2,geo.param1)
mdb.models['Model-1'].Pressure(amplitude=UNSET, createStepName='Step-1', 
    distributionType=UNIFORM, field='', magnitude=-0.014286, name='Load-1', 
    region=Region(side2Faces=face4A))

for h in range(0,len(spacing)):
    load1=float(0)
    load2a=float(-0.024762)
    load3a=float(-0.028571)
    load2b=float(-0.025714)
    load3b=float(-0.028571)
    if h<2 or h>len(spacing)-3:
        dummy=2
    else:
        dummy=1
    for i in range(0,len(recx1)-dummy):
        if recx1[i]>sec.param1/2:
            if recx1[i]<geo.param4*2/3:
                beamEdge=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].edges.findAt(
                    ((spacing[h], ((recx1[i]+recx1[i+1]))/2+sec.param4/2, ((recy1[i]+recy1[i+1]))/2+(geo.param1-geo.param5)),))
                mdb.models['Model-1'].LineLoad(comp1=load1, comp2=load2a, comp3=load3a, createStepName='Step-1', name=
                    'LoadA-%s-%s'%(h,i), region=Region(
                    edges=beamEdge))
            else:
                beamEdge=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].edges.findAt(
                    ((spacing[h], ((recx1[i]+recx1[i+1]))/2+sec.param4/2, ((recy1[i]+recy1[i+1]))/2+(geo.param1-geo.param5)),))
                mdb.models['Model-1'].LineLoad(comp1=load1, comp2=load2b, comp3=load3b, createStepName='Step-1', name=
                    'LoadA-%s-%s'%(h,i), region=Region(
                    edges=beamEdge))

for h in range(0,len(spacing)):
    load1=float(0)
    load2a=float(-0.024762)
    load3a=float(-0.028571)
    load2b=float(-0.014286)
    load3b=float(-0.028571)
    if h<2 or h>len(spacing)-3:
        dummy=2
    else:
        dummy=1
    for i in range(0,len(recx1)-dummy):
        if recx1[i]>sec.param1/2:
            if recx1[i]<geo.param4*2/3:
                beamEdge=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].edges.findAt(
                    ((spacing[h], -((recx1[i]+recx1[i+1]))/2-sec.param4/2, ((recy1[i]+recy1[i+1]))/2+(geo.param1-geo.param5)),))
                mdb.models['Model-1'].LineLoad(comp1=load1, comp2=load2a, comp3=load3a, createStepName='Step-1', name=
                    'LoadB-%s-%s'%(h,i), region=Region(
                    edges=beamEdge))
            else:
                beamEdge=mdb.models['Model-1'].rootAssembly.instances['Part-5-1'].edges.findAt(
                    ((spacing[h], -((recx1[i]+recx1[i+1]))/2-sec.param4/2, ((recy1[i]+recy1[i+1]))/2+(geo.param1-geo.param5)),))
                mdb.models['Model-1'].LineLoad(comp1=load1, comp2=load2b, comp3=load3b, createStepName='Step-1', name=
                    'LoadB-%s-%s'%(h,i), region=Region(
                    edges=beamEdge))

# Create Job and Run Job
mdb.Job(atTime=None, contactPrint=OFF, description='', echoPrint=OFF, 
    explicitPrecision=SINGLE, getMemoryFromAnalysis=True, historyPrint=OFF, 
    memory=90, memoryUnits=PERCENTAGE, model='Model-1', modelPrint=OFF, 
    multiprocessingMode=DEFAULT, name='Job-1', nodalOutputPrecision=SINGLE, 
    numCpus=1, numGPUs=0, queue=None, resultsFormat=ODB, scratch='', type=
    ANALYSIS, userSubroutine='', waitHours=0, waitMinutes=0)
mdb.jobs['Job-1'].submit(consistencyChecking=OFF)




