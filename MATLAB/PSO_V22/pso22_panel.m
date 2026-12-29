function f=pso22_panel()
% Display saved, independently checked V2.2 results. No optimizer on startup.
root=fileparts(fileparts(mfilename('fullpath')));
out=fullfile(root,'Results','PSO_V22');
folders={fullfile(out,'ilk_arama'),fullfile(out,'ikinci_arama'),out};
D=load(fullfile(folders{2},'comparison.mat'));
assert(isequal(D.res.pso,D.G{2,2:6}));
ink=[.06 .16 .26]; blue=[.02 .37 .57]; orange=[.76 .28 .09];
paper=[.955 .969 .98];muted=[.27 .35 .44];green=[.02 .43 .36];
sz=get(groot,'ScreenSize'); w=min(1230,max(990,sz(3)-65));h=min(805,max(635,sz(4)-105));
f=uifigure('Name','Denge Robotu   •   V2.2    |    PID ve PSO karşılaştırması','Theme','light',...
    'Color',paper,'Position',[30 45 w h],'Visible','off','Tag','PSO22');
movegui(f,'center');
g=uigridlayout(f,[5 2]);g.ColumnWidth={'1x',360};g.RowHeight={52,38,'1x',38,26};
g.Padding=[15 10 15 8];g.ColumnSpacing=12;g.RowSpacing=8;g.BackgroundColor=paper;
head=uigridlayout(g,[1 2]);head.Layout.Column=[1 2];head.BackgroundColor=ink;
head.ColumnWidth={'1x',380};head.Padding=[16 3 16 3];
uilabel(head,'Text','Denge robotu    /    V2.2     •     PID ve PSO','FontSize',20,'FontWeight','bold','FontColor','white');
uilabel(head,'Text','200 Hz kontrol     |     1200 Hz     |     3000 Hz/s','HorizontalAlignment','right','FontSize',14,'FontColor','white');
bar=uigridlayout(g,[1 4]);bar.ColumnWidth={'1x',58,'1x','1.4x'};bar.Padding=[0 1 0 1];bar.BackgroundColor=paper;
search=uidropdown(bar,'Items',{'PSO 1  /  5 s','PSO 2  /  12 s','PSO 3  /  20 s'},'ItemsData',1:3,'Value',2,'ValueChangedFcn',@pick,'Tag','Search');
uilabel(bar,'Text','Senaryo','FontColor',ink,'FontWeight','bold');
scenario=uidropdown(bar,'Items',D.labels,'ItemsData',1:numel(D.names),'Value',3,'ValueChangedFcn',@refresh,'Tag','Scenario');
view=uidropdown(bar,'Items',{'Açı ve hız komutu','İntegral ve net STEP','Yön değiştirme deneyi','PSO yakınsaması'},...
    'ItemsData',1:4,'Value',1,'ValueChangedFcn',@refresh,'Tag','View');
tag=uilabel(g,'Text','SİMÜLASYON    /    Fiziksel test yapılmadı','FontWeight','bold','FontSize',13,...
    'BackgroundColor',[1 .94 .84],'HorizontalAlignment','center','FontColor',[.52 .27 .05]);
chart=uipanel(g,'BackgroundColor','white','BorderType','none');
rg=uigridlayout(g,[4 1]);rg.RowHeight={23,161,23,'1x'};rg.Padding=[9 6 9 7];rg.RowSpacing=4;rg.BackgroundColor='white';
uilabel(rg,'Text','Kontrol parametreleri','FontColor',ink,'FontWeight','bold','FontSize',15);
gains=[{'Kp';'Ki';'Kd';'I sınırı (Hz)';'D filtresi (ms)'} num2cell([D.res.pid(:) D.res.pso(:)])];
gainTable=tab(rg,gains); gainTable.ColumnWidth={'1x',75,75};
resultTitle=uilabel(rg,'Text','','FontColor',ink,'FontWeight','bold','FontSize',14);
results=tab(rg,cell(1,3));results.ColumnWidth={'1x',91,91};
actions=uigridlayout(g,[1 3]);actions.Padding=[0 0 0 0];actions.ColumnWidth={'1x','1x','1x'};actions.BackgroundColor=paper;
uibutton(actions,'Text','Tüm sonuçlar','ButtonPushedFcn',@showAll);
uibutton(actions,'Text','CSV klasörünü aç','ButtonPushedFcn',@(~,~)winopen(folders{search.Value}));
uibutton(actions,'Text','MATLAB’a aktar','ButtonPushedFcn',@sendData,'BackgroundColor',blue,'FontColor','white','FontWeight','bold');
uibutton(g,'Text','Seçili PSO senaryosunu Simulink’te çalıştır','ButtonPushedFcn',@simulate);
note=uilabel(g,'Text','','FontColor',muted,'FontSize',12);
note.Layout.Column=[1 2];
refresh();f.Visible='on';drawnow;
    function t=tab(parent,data)
        t=uitable(parent,'Data',data,'ColumnName',{'Ölçüt','PID','PSO'},'RowName',{},'FontSize',12,...
            'BackgroundColor',[1 1 1; .95 .97 .99],'ForegroundColor',ink);
        addStyle(t,uistyle('FontColor',orange,'FontWeight','bold'),'column',2);
        addStyle(t,uistyle('FontColor',blue,'FontWeight','bold'),'column',3);
    end
    function pick(varargin)
        D=load(fullfile(folders{search.Value},'comparison.mat'));
        if ~isfield(D,'turn')
            [D.delay,D.turn]=pso22_turn([D.res.pid;D.res.pso],v22_case());
        end
        gains(:,2:3)=num2cell([D.res.pid(:) D.res.pso(:)]);
        gainTable.Data=gains;
        refresh();
    end
    function refresh(varargin)
        idx=scenario.Value; rows=D.S(2*idx-1:2*idx,:);
        resultTitle.Text=['Model sonucu    /    ' D.labels{idx}];
        data={'Durum';'Etkin süre (s)';'Tepe (°)';'Ortak RMS (°)';'±0,25° yerleşme (s)';'Tepe komut (Hz)';'Net STEP tepe';'Rampa sınırı (%)';'Faz riski'};
        for col=1:2
            z=rows(col,:);state=char(z.result);
            if z.pass,state='Süre doldu';end
            settling='—';if isfinite(z.settle_s),settling=sprintf('%.3f',z.settle_s);end
            risk='Yok';if z.phaseRisk,risk='Var';end
            data(:,col+1)={state;sprintf('%.3f',z.active_s);sprintf('%.3f',z.peak_deg);sprintf('%.3f',z.commonRMS_deg);...
              settling;sprintf('%.1f',z.maxHz);sprintf('%.1f',z.maxNetSteps);sprintf('%.1f',z.ramp_pct);risk};
        end
        results.Data=data;
        delete(chart.Children);
        g2=tiledlayout(chart,2,1,'Padding','loose','TileSpacing','compact');
        a=nexttile(g2); b=nexttile(g2);
        for ax=[a b]
            hold(ax,'on');grid(ax,'on');ax.Box='off';ax.FontSize=11;ax.XColor=muted;ax.YColor=muted;
            ax.GridAlpha=.12;
        end
        C=[orange;blue];
        if view.Value<=2
            for j=1:2
                T=D.runs{idx,j}; col=C(j,:);
                if view.Value==1
                    ya=rad2deg(T.theta-T.reference); yb=T.velHz;
                else
                    ya=T.I; yb=[0;cumsum(T.hzL(1:end-1))*.005];
                end
                plot(a,T.t,ya,'Color',col,'LineWidth',1.6);
                plot(b,T.t,yb,'Color',col,'LineWidth',1.6);
                if ~rows.pass(j)
                    xline(a,rows.active_s(j),':','Color',col,'HandleVisibility','off');
                    xline(b,rows.active_s(j),':','Color',col,'HandleVisibility','off');
                end
            end
            if view.Value==1
                title(a,'Gövde açısı  (°)');title(b,'Rampalı motor komutu  (Hz)');
                for y=[-.25 .25],yline(a,y,'--','Color',green,'HandleVisibility','off');end
            else
                title(a,'İntegral katkısı  (Hz)');title(b,'Net STEP komutu  (darbe)');
                for y=[-320 320],yline(b,y,'--','Color',muted);end
            end
            xmax=max(rows.end_s);xlim(a,[0 xmax]);xlim(b,[0 xmax]);xlabel(b,'Zaman (s)');
            legend(a,{'V2.2 PID','PSO adayı'},'Location','best','Orientation','horizontal');
            note.Text=sprintf('Ortak RMS ilk %.3f s için hesaplandı. Noktalı çizgi koruma sınırını, — işareti yerleşme sağlanamadığını gösterir.',rows.common_s(1));
        elseif view.Value==3
            A=D.turn; x=(A(:,1)-4.1)*1000;plot(a,x,A(:,2),'Color',ink,'LineWidth',1.7);
            for j=1:2,plot(b,x,A(:,j+2),'Color',C(j,:),'LineWidth',1.7);end
            for ax=[a b],xlim(ax,[-180 900]);xline(ax,0,':','HandleVisibility','off');end
            title(a,'Yapay açı girişi  (°)');title(b,'Motor komutu  (Hz)');xlabel(b,'Açı sıfır geçişine göre zaman (ms)');
            legend(b,{'V2.2 PID','PSO adayı'},'Location','best');
            note.Text=sprintf('Ters komut   •   PID %.0f ms   /   PSO %.0f ms. Erken dönüş 0 ms sayılır. 1000 ms, süresinde dönüş yok. Senaryodan bağımsız.',1000*D.delay);
        else
            H=D.res.history;semilogy(a,H(:,1),H(:,2),'Color',blue,'LineWidth',2);
            a.YScale='log';title(a,'En düşük amaç değeri  J  •  logaritmik ölçek');
            L=D.res.lo;U=D.res.hi;plot(b,H(:,1),(H(:,4:end)-L)./(U-L),'LineWidth',1.4);
            title(b,'En iyi adayın aralık içindeki konumu  (0–1)');xlabel(b,'İterasyon');
            legend(b,{'Kp','Ki','Kd','I sınırı','D filtresi'},'Orientation','horizontal','Location','best');
            note.Text=sprintf('%d parçacık   /   %d iterasyon   /   %g s   •   J düşük olduğunda daha iyi.  PID %.2f   /   PSO %.2f',D.res.n,D.res.iters,D.res.duration,D.res.baseCost,D.res.cost);
        end
    end
    function sendData(varargin)
        i=scenario.Value; A=D; A.PID=D.runs{i,1};A.PSO=D.runs{i,2};
        A.config=pso22_case(D.names{i},D.res.pso);A.selected=D.names{i};
        A.all=readtable(fullfile(out,'all_runs.csv'));
        assignin('base','PSO22',A); note.Text='Çalışma alanı güncellendi. PSO22.PID  •  PSO22.PSO  •  PSO22.G  •  PSO22.S  •  PSO22.config';
    end
    function showAll(varargin)
        win=uifigure('Name','V2.2    /    Senaryo karşılaştırması','Theme','light','Position',[50 80 1040 480]);movegui(win,'center');
        layout=uigridlayout(win,[4 1]);layout.RowHeight={22,113,22,'1x'};
        uilabel(layout,'Text','Üç aramanın aynı senaryolardaki sonuçları  •  Süreler saniye, açı değerleri derece','FontWeight','bold');
        A=readtable(fullfile(out,'all_runs.csv'));
        uitable(layout,'Data',A,'RowName',{});
        uilabel(layout,'Text',sprintf('PSO %d  /  V2.2 karşılaştırması  •  Sütunların tamamı için sağa kaydırın',search.Value),'FontWeight','bold');
        aTable=uitable(layout,'Data',D.S,'RowName',{});
        aTable.ColumnWidth='auto';
    end
    function simulate(src,~)
        src.Enable='off';i=scenario.Value;note.Text='Simulink çalışıyor…';drawnow
        try
            T=run_simulation(pso22_case(D.names{i},D.res.pso),'simulink');
            assignin('base','PSO22_sim',T);ref=D.runs{i,2};
            assert(isequal(size(T),size(ref)));
            note.Text=sprintf('Simulink    /    %s   •   PSO22_sim güncellendi. MATLAB ile en büyük mutlak fark %.3g',D.labels{i},max(abs(T{:,:}-ref{:,:}),[],'all'));
        catch ex
            note.Text='Simulink tamamlanamadı.';uialert(f,ex.message,'Simulink');
        end
        src.Enable='on';
    end
end
