function visor_robot_v13(varargin)
% Visor 3D ligero del robot V13 (reemplaza a Mechanics Explorer).
% visor_robot_v13('init')                          -> crea la ventana
% visor_robot_v13(R1,p1,...,R6,p6,modo,q,pef,tau,T)  -> actualiza poses y numeros (T = T_7_0)
persistent f t ttl txt
if nargin==1 || isempty(f) || ~isvalid(f)
    [f,t,ttl,txt] = crear();
    if nargin==1, return; end
end
for k=1:6
    R = reshape(double(varargin{2*k-1}),3,3);
    p = double(varargin{2*k}(:));
    t(k+1).Matrix = [R p; 0 0 0 1];
end
if nargin>=13
    if varargin{13}>0.5
        ttl.String='Modo ORIENTACION  (A = cambiar)'; ttl.Color=[0.85 0.35 0.05];
    else
        ttl.String='Modo POSICION  (A = cambiar)'; ttl.Color=[0.05 0.35 0.75];
    end
end
if nargin>=15
    q = rad2deg(double(varargin{14}(:)))';
    pe = 1000*double(varargin{15}(:));
    s = {};
    if nargin>=17
        T = double(varargin{17});
        s{end+1} = 'T_7^0 (punta respecto a la base)';
        for i=1:4
            if i<4, s{end+1} = sprintf('| %7.3f %7.3f %7.3f  %8.4f |',T(i,1),T(i,2),T(i,3),T(i,4)); %#ok<AGROW>
            else,   s{end+1} = sprintf('| %7.0f %7.0f %7.0f  %8.0f |',T(i,1),T(i,2),T(i,3),T(i,4)); end %#ok<AGROW>
        end
        s{end+1} = '';
    end
    s{end+1} = sprintf('q [%s] =',char(176));
    s{end+1} = sprintf('[%6.1f %6.1f %6.1f %6.1f %6.1f %6.1f]',q);
    s{end+1} = '';
    s{end+1} = 'P punta [mm] =';
    s{end+1} = sprintf('[%7.1f ; %7.1f ; %7.1f]',pe);
    if nargin>=16
        tau = double(varargin{16}(:))';
        s{end+1} = '';
        s{end+1} = sprintf('tau [N%sm] =',char(183));
        s{end+1} = sprintf('[%6.2f %6.2f %6.2f %6.2f %6.2f %6.2f]',tau);
    end
    txt.String = s;
end
drawnow
end

function [f,t,ttl,txt] = crear()
nom = {'base_link','link_1','link_2','link_3','link_4','link_5','link_6'};
col = [0.35 0.37 0.40; 0.80 0.82 0.85; 0.72 0.76 0.82; 0.80 0.82 0.85; ...
       0.72 0.76 0.82; 0.80 0.82 0.85; 0.95 0.55 0.15];
d = fileparts(mfilename('fullpath'));
f = figure('Name','Robot 6GDL V13 - visor rapido','NumberTitle','off','Color',[0.97 0.97 0.98],'Position',[80 80 1300 650]);
ax = axes(f,'Position',[0.01 0.05 0.56 0.88]); hold(ax,'on'); axis(ax,'equal'); grid(ax,'on');
xlabel(ax,'x [m]'); ylabel(ax,'y [m]'); zlabel(ax,'z [m]');
t = gobjects(1,7);
for k=1:7
    TR = stlread(fullfile(d, ['V13_' nom{k} '_ligero.STL']));
    F = TR.ConnectivityList; V = TR.Points;
    if size(F,1) > 6000
        [F,V] = reducepatch(F,V,6000);
    end
    t(k) = hgtransform('Parent',ax);
    patch('Faces',F,'Vertices',V,'Parent',t(k),'FaceColor',col(k,:), ...
          'EdgeColor','none','FaceLighting','gouraud','AmbientStrength',0.4);
end
axis(ax,[-0.45 0.45 -0.45 0.45 0 0.65]); ax.Color=[0.93 0.94 0.96]; ax.GridColor=[0.5 0.5 0.5];
axis(ax,'vis3d'); view(ax,135,22); camlight(ax,'headlight'); lighting(ax,'gouraud');
ttl = title(ax,'Modo POSICION  (A = cambiar)','FontSize',16,'Color',[0.05 0.35 0.75]);
txt = uicontrol(f,'Style','text','Units','normalized','Position',[0.58 0.05 0.41 0.85], ...
    'FontName','Consolas','FontSize',13,'HorizontalAlignment','left', ...
    'BackgroundColor',[0.97 0.97 0.98],'ForegroundColor',[0.08 0.10 0.15],'FontWeight','bold','String','');
rotate3d(ax,'on');
end
