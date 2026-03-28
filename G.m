function [fitness,C1,C2]=G(gparam,sparam,pload1,type)
tic
%% Clean previous analysis
strarray=["jnl";"py";"m";"jpg";"mat"];
cleandata(strarray)
delete('Test1.py')
mydir=sprintf('%s\\Figure',cd);

%% Replace
origPY='Test1.jnl';
newPy='Test1.py';

%Baca isi original Py file dan simpan dalam bentuk string
readFid=fopen(origPY,'r');
writePy=char(fread(readFid, 'uchar')');
fclose(readFid);

gparam(3)=round(gparam(3));
gparam(5)=round(gparam(5)/10)*10;
gparam(6)=round(gparam(6)/10)*10;
gparam(7)=round(gparam(7));

sparam(1)=round(sparam(1)/10)*10;
sparam(2)=round(sparam(2));
sparam(3)=round(sparam(3)/10)*10;
sparam(4)=round(sparam(4)/10)*10;
sparam(5)=round(sparam(5));
sparam(6)=round(sparam(6));
sparam(7)=round(sparam(7));
sparam(8)=round(sparam(8)/10)*10;
sparam(9)=round(sparam(9));
sparam(10)=round(sparam(10));

if sparam(1)-sparam(4)<100
    sparam(4)=sparam(1)-100;
end

% Calculate Objective function
[fitness,elliperimeter]=fobj(gparam,sparam);

% Calculate Load and Arc Points
wload=WindLoad(gparam);
[lparamw,lparamey,lparamex]=precalc(gparam,pload1,wload,fitness,elliperimeter);

if type==1
    lparam=lparamw;
elseif type==2
    lparam=lparamey;
else
    lparam=lparamex;
end

clist='a':'z';
for i=1:length(gparam)
    writePy=strrep(writePy,sprintf('gparam-%s',clist(i)),num2str(gparam(i)));
end
for i=1:length(sparam)
    writePy=strrep(writePy,sprintf('sparam-%s',clist(i)),num2str(sparam(i)));
end
for i=1:length(lparam)
    writePy=strrep(writePy,sprintf('lparam-%s',clist(i)),num2str(lparam(i)));
end

writeFid=fopen(newPy,'w');
fprintf(writeFid,'%s' ,writePy);
fclose(writeFid);

%% Run Abaqus
!abaqus cae noGUI=Test1.py

%% Extract Result
!abaqus python ExtractOutput.py -odb;
A1 = readmatrix('NODECOORDOUTPUT.txt');
A2 = readmatrix('DISPOUTPUT.txt');
A2=abs(A2(:,2));

B1 = readmatrix('ELEMCOORDOUTPUT.txt');
B2 = readmatrix('ELLABEL.txt');
B3 = readmatrix('STRSOUTPUT.txt');

for i=1:length(B1)
    if sum(~isnan(B1(i,:)))==3
        d1(i,:)=mean(A1(B1(i,1:3),:));
    else
        d1(i,:)=mean(A1(B1(i,:),:));
    end
end
B1=d1;
clear d1

d1=[];
for i=1:length(B2)
    if length(find(d1==B2(i)))==0
        d1=vertcat(d1,B2(i));
    end
end
for i=1:length(d1)
    d2(i,:)=mean(B3(B2==d1(i)));
end
B3=d2;
clear d1 d2

figure(1)
idx=find(A2>50);
C1=max(A2);
hold on
scatter3(A1(:,1),A1(:,2),A1(:,3),1,'blue','filled')
scatter3(A1(idx,1),A1(idx,2),A1(idx,3),20,'red','filled')
view(-50,40)
title(sprintf('Max Disp=%d',max(A2)))
saveas(figure(1),fullfile(mydir,'FigureD.jpg'));
close(figure(1))

figure(2)
idx=find(B3>250);
C2=max(B3);
hold on
scatter3(B1(:,1),B1(:,2),B1(:,3),1,'blue','filled')
scatter3(B1(idx,1),B1(idx,2),B1(idx,3),20,'red','filled')
view(-50,40)
title(sprintf('Max Mises=%d',max(B3)))
saveas(figure(2),fullfile(mydir,'FigureS.jpg'));
close(figure(2))

if C1<-50 || C2>250
    fitness=Inf;
end

clear A1 A2 B1 B2 B3
disp(toc)
end

function cleandata(strarray)
file=dir;
fname={file.name};
fisdir=[file.isdir];
fname=fname(~fisdir);

for i=1:length(fname)
    d1=fname{i};
    d2=strfind(d1,'.');
    d2=d2(end);
    d3=strncmp(d1(d2+1:end),strarray,length(d1(d2:end)));
    if sum(d3)<1
        delete(d1)
        pause(0.1)
    end
end
end