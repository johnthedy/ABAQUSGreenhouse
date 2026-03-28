from odbAccess import *
from abaqusConstants import *
#OPEN ODB
odb=openOdb('Job-1.odb')

#RECORD NODE COORDINATES AND NODE LABEL
NODECOORD=[]
for node in odb.rootAssembly.instances['PART-5-1'].nodes:
    NODECOORD.append(list(node.coordinates))

with open('NODECOORDOUTPUT.txt', 'w') as f:
    for line in NODECOORD:
        f.write("%s %s %s\n" % (line[0],line[1],line[2]))
f.close()

#RECORD ELEMENT COORDINATES AND ELEMENT LABEL
ELEMCOORD=[]
for elem in odb.rootAssembly.instances['PART-5-1'].elements:
    ELEMCOORD.append(list(elem.connectivity))

with open('ELEMCOORDOUTPUT.txt', 'w') as f:
    for line in ELEMCOORD:
        if len(line)<4:
            f.write("%s %s %s\n" % (line[0],line[1],line[2]))
        else:
            f.write("%s %s %s %s\n" % (line[0],line[1],line[2],line[3]))
f.close()

lastFrame=odb.steps['Step-1'].frames[-1]
disp=lastFrame.fieldOutputs['U']
strs=lastFrame.fieldOutputs['S']
fieldValues1=disp.values
fieldValues2=strs.values
NODEDISP=[]
for v in fieldValues1:
    NODEDISP.append([v.data[0], v.data[1], v.data[2]])

ELSTRESS=[]
ELLABEL=[]
for v in fieldValues2:
    ELSTRESS.append(v.mises)
    ELLABEL.append(v.elementLabel)

with open('DISPOUTPUT.txt', 'w') as f:
    for line in NODEDISP:
        f.write("%s %s %s\n" % (line[0],line[1],line[2]))
f.close()

with open('STRSOUTPUT.txt', 'w') as f:
    for line in ELSTRESS:
        f.write("%s\n" % (line))
f.close()

with open('ELLABEL.txt', 'w') as f:
    for line in ELLABEL:
        f.write("%s\n" % (line))
f.close()
