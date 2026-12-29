%% 
%% V2.2 • PID ve PSO karşılaştırması | Çevrimdışı
% Run ile kayıtlı sonuçları aç. Karta ve seri porta erişim yoktur.
psoRoot=fileparts(mfilename('fullpath'));
addpath(psoRoot,fullfile(psoRoot,'PSO_V22'));
PSO22_panel=pso22_panel();
% Başlangıçta en uzun doğrulanmış +1° koşusunun sonuçlarını göster.
PSO22=load(fullfile(psoRoot,'Results','PSO_V22','ikinci_arama','comparison.mat'));
PSO22.all=readtable(fullfile(psoRoot,'Results','PSO_V22','all_runs.csv'));
PSO22.PID=PSO22.runs{3,1}; PSO22.PSO=PSO22.runs{3,2}; PSO22.selected='arti1';
PSO22.config=pso22_case(PSO22.selected,PSO22.res.pso);
disp(PSO22.all)
