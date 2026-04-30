%% CODE

clearvars
close all
clc
IPend = IPend_parameters();          % Inizializzo i parametri del sistema





% Task 2


% 2.1 ------ Risposta libera, modello non-lineare

    t0_21 = 0; tf_21 = 100;                                              % Intervallo di simulazione
    x0_21 = [0 ; 0 ; deg2rad(1) ; 0];                                    % Condizioni iniziali
    input_fun = @(t, x) IPend_no_input(t);                               % Input nullo
    disturbance_fun = @(t,x) IPend_no_disturbance(t);                    % Disturbo nullo
    
    odefun_21 = @(t,x) IPend_f(t,x,input_fun, disturbance_fun, IPend);   % Funzione di stato

    % Integrazione con EA con passo h=0.001

    h = 0.001;   
    [t_21_EA,x_21_EA] = ode_Euler_f(odefun_21,[t0_21 tf_21],x0_21,h);
    
    s_21_EA = x_21_EA(1,:);                                              % Vettore delle posizioni del carrello
    theta_21_EA = x_21_EA(3,:);                                          % Vettore degli angoli del pendolo

    % Integrazione con EI con passo h=0.001

    h = 0.001;
    [t_21_EI,x_21_EI] = ode_Euler_b(odefun_21,[t0_21 tf_21],x0_21,h);
    
    s_21_EI = x_21_EI(1,:);         % Vettore delle posizioni del carrello
    theta_21_EI = x_21_EI(3,:);     % Vettore degli angoli del pendolo

    % Integrazione con ode45 

    ODE_obj_21 = ode;
    ODE_obj_21.ODEFcn = odefun_21;
    
    ODE_obj_21.InitialValue = x0_21;
    ODE_obj_21.Solver = 'ode45';
    ODE_obj_21.RelativeTolerance = 1e-6;        % Tolleranza relativa 1e-6
    ODE_obj_21.AbsoluteTolerance = 1e-12;       % Tolleranza assoluta 1e-12
    
    ODEResults_obj_21_45 = solve(ODE_obj_21,t0_21,tf_21);
    t_21_ODE45 = ODEResults_obj_21_45.Time;     
    x_21_ODE45 = ODEResults_obj_21_45.Solution; 
    
    s_21_ODE45 = x_21_ODE45(1,:);       % Vettore delle posizioni del carrello
    theta_21_ODE45 = x_21_ODE45(3,:);   % Vettore degli angoli del pendolo

    % Integrazione con ode89

    ODE_obj_21 = ode;
    ODE_obj_21.ODEFcn = odefun_21;
    
    ODE_obj_21.InitialValue = x0_21;
    ODE_obj_21.Solver = 'ode89';
    ODE_obj_21.RelativeTolerance = 1e-6;        % Tolleranza relativa 1e-6
    ODE_obj_21.AbsoluteTolerance = 1e-12;       % Tolleranza assoluta 1e-12
    
    ODEResults_obj_21_89 = solve(ODE_obj_21,t0_21,tf_21);
    t_21_ODE89 = ODEResults_obj_21_89.Time;     
    x_21_ODE89 = ODEResults_obj_21_89.Solution; 
    
    s_21_ODE89 = x_21_ODE89(1,:);       % Vettore delle posizioni del carrello
    theta_21_ODE89 = x_21_ODE89(3,:);   % Vettore degli angoli del pendolo

    % Plot di posizione e angolo per i tre solutori

    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(t_21_EA, rad2deg(theta_21_EA), 'LineWidth', 0.5);
    xlabel('t [s]');
    ylabel('\theta_{NL} [deg] (EA)');
    grid on;
    
    nexttile;
    plot(t_21_EI, rad2deg(theta_21_EI), 'LineWidth', 0.5);
    xlabel('t [s]');
    ylabel('\theta_{NL} [deg] (EI)');
    grid on;
    
    nexttile;
    plot(t_21_ODE45, rad2deg(theta_21_ODE45), 'LineWidth', 0.5);
    xlabel('t [s]');
    ylabel('\theta_{NL} [deg] (ODE)');
    grid on;
    title(tlo, '2.1 Risposta libera (non-lineare): angolo \theta')
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(t_21_EA, s_21_EA, 'LineWidth', 0.5);
    xlabel('t [s]');
    ylabel('x_{NL} [m] (EA)');
    grid on;
    
    nexttile;
    plot(t_21_EI, s_21_EI, 'LineWidth', 0.5);
    xlabel('t [s]');
    ylabel('x_{NL} [m] (EI)');
    grid on;
    
    nexttile;
    plot(t_21_ODE45, s_21_ODE45, 'LineWidth', 0.5);
    xlabel('t [s]');
    ylabel('x_{NL} [m] (ODE)');
    grid on;
    title(tlo, '2.1 Risposta libera (non-lineare): posizione x')

    % Plot dei passi di integrazione di ODE

    hvec_21_45 = [0; diff(t_21_ODE45)'];
    hvec_21_89 = [0; diff(t_21_ODE89)'];
    
    figure();
    tlo = tiledlayout(1, 2,'TileSpacing','loose');
    nexttile;
    plot(1:length(t_21_ODE45),hvec_21_45);
    xlabel('n');
    ylabel('h');
    title('Ode45','Interpreter','latex');
    grid on;

    nexttile;
    plot(1:length(t_21_ODE89),hvec_21_89);
    xlabel('n');
    ylabel('h');
    title('Ode89','Interpreter','latex');
    grid on;
    
    title(tlo, '2.1 Risposta libera (non-lineare): passo di integrazione di ODE');


% 2.2 ------ Risposta al disturbo rettangolare, modello non-lineare

    t0_22 = 0; tf_22 = 50;                                              % Intervallo di simulazione
    x0_22 = [0 ; 0 ; 0 ; 0];                                            % Condizioni iniziali nulle
    input_fun = @(t, x) IPend_no_input(t);                              % Input nullo
    disturbance_fun = @(t) IPend_rect_disturbance(t, [1, 3], 1);        % Disturbo di ampiezza 1 nell'intervallo [1, 3]
    
    odefun_22 = @(t,x) IPend_f(t,x,input_fun,disturbance_fun,IPend);    % Funzione di stato

    % Integrazione con EA con passo h=0.001

    h =  0.001; 
    [t_22_EA,x_22_EA] = ode_Euler_f(odefun_22,[t0_22 tf_22],x0_22,h);
    
    s_22_EA = x_22_EA(1,:);         % Vettore delle posizioni del pendolo
    theta_22_EA = x_22_EA(3,:);     % Vettore degli angoli del pendolo

    % Integrazione con EI con passo h=0.001

    h = 0.001;
    [t_22_EI,x_22_EI] = ode_Euler_b(odefun_22,[t0_22 tf_22],x0_22,h);
    
    s_22_EI = x_22_EI(1,:);         % Vettore delle posizioni del pendolo
    theta_22_EI = x_22_EI(3,:);     % Vettore degli angoli del pendolo

    % Integrazione con ode45

    ODE_obj_22 = ode;
    ODE_obj_22.ODEFcn = odefun_22;
    
    ODE_obj_22.InitialValue = x0_22;
    ODE_obj_22.Solver = 'ode45';
    ODE_obj_22.RelativeTolerance = 1e-6;        % Tolleranza relativa 1e-6
    ODE_obj_22.AbsoluteTolerance = 1e-12;       % Tolleranza relativa 1e-12
    
    ODEResults_obj_22 = solve(ODE_obj_22,t0_22,tf_22);
    t_22_ODE = ODEResults_obj_22.Time;
    x_22_ODE = ODEResults_obj_22.Solution;
    
    s_22_ODE = x_22_ODE(1,:);       % Vettore delle posizioni del pendolo
    theta_22_ODE = x_22_ODE(3,:);   % Vettore degli angoli del pendolo
    
    % Plot di posizione e angolo per i tre solutori
    
        % % Calcolo del vettore disturbo per il plot (EA)
        u_plot_EA = zeros([length(t_22_EA),1]);
        for i = 1 : length(t_22_EA)
            u_plot_EA(i,:) = disturbance_fun(t_22_EA(i));
        end
    
        % % Calcolo del vettore disturbo per il plot (EI)
        u_plot_EI = zeros([length(t_22_EI),1]);
        for i = 1 : length(t_22_EI)
            u_plot_EI(i,:) = disturbance_fun(t_22_EI(i));
        end
    
        % % Calcolo del vettore disturbo per il plot (ODE)
        u_plot_ODE = zeros([length(t_22_ODE),1]);
        for i = 1 : length(t_22_ODE)
            u_plot_ODE(i,:) = disturbance_fun(t_22_ODE(i));
        end
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    yyaxis left
    plot(t_22_EA, rad2deg(theta_22_EA), 'LineWidth', 0.5);      % Angolo EA
    xlabel('t [s]'); ylabel('\theta_{NL} [deg] (EA)');
    grid on;
    yyaxis right
    plot(t_22_EA, u_plot_EA, '--');
    ylabel('Disturbance d(t)', 'FontSize', 8);
    
    nexttile;
    yyaxis left
    plot(t_22_EI, rad2deg(theta_22_EI), 'LineWidth', 0.5);      % Angolo EI
    xlabel('t [s]'); ylabel('\theta_{NL} [deg] (EI)');
    grid on;
    yyaxis right
    plot(t_22_EI, u_plot_EI, '--');
    ylabel('Disturbance d(t)', 'FontSize', 8);
    
    nexttile;
    yyaxis left
    plot(t_22_ODE, rad2deg(theta_22_ODE), 'LineWidth', 0.5);    % Angolo ODE
    xlabel('t [s]'); ylabel('\theta_{NL} [deg] (ODE)');
    grid on;
    yyaxis right
    plot(t_22_ODE, u_plot_ODE, '--');
    ylabel('Disturbance d(t)', 'FontSize', 8);
    title(tlo, '2.2 Risposta al disturbo (non-lineare): angolo \theta')
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    yyaxis left
    plot(t_22_EA, s_22_EA, 'LineWidth', 0.5);           % Posizione EA
    xlabel('t [s]'); ylabel('x_{NL} [m] (EA)');
    grid on;
    yyaxis right
    plot(t_22_EA, u_plot_EA, '--');
    ylabel('Disturbance d(t)', 'FontSize', 8);
    
    nexttile;
    yyaxis left
    plot(t_22_EI, s_22_EI, 'LineWidth', 0.5);           % Posizione EI
    xlabel('t [s]'); ylabel('x_{NL} [m] (EI)');
    grid on;
    yyaxis right
    plot(t_22_EI, u_plot_EI, '--');
    ylabel('Disturbance d(t)', 'FontSize', 8);
    
    nexttile;
    yyaxis left
    plot(t_22_ODE, s_22_ODE, 'LineWidth', 0.5);          % Posizione ODE
    xlabel('t [s]'); ylabel('x_{NL} [m] (ODE)');
    grid on;
    yyaxis right
    plot(t_22_ODE, u_plot_ODE, '--');
    ylabel('Disturbance d(t)', 'FontSize', 8);
    title(tlo, '2.2 Risposta al disturbo (non-lineare): posizione x')

    % Plot dei passi di integrazione di ODE

    hvec_22 = [0; diff(t_22_ODE)'];
    
    figure();
    tlo = tiledlayout(1, 1, 'TileSpacing','loose');
    plot(1:length(t_22_ODE),hvec_22);
    xlabel('n');
    ylabel('h');
    grid on
    title(tlo, '2.2 Risposta al disturbo (non-lineare): passo di integrazione di ODE')




% Task 3

    % Plot risultati di Simulink

    x0_31 = x0_22;                           % Condizioni iniziali nulle (punto 2.2)
    sim1 = sim("Model_06_01_1.slx");         % Run del primo modello simulink   
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(sim1.tout,sim1.d_sm);% Plot disturbo
    ylabel('Disturbance d(t)');
    grid on;
    
    nexttile;
    plot(sim1.tout,squeeze(sim1.x1_31));                             % Plot posizione
    ylabel('position x(t)');
    grid on;
    
    nexttile;
    plot(sim1.tout,rad2deg(squeeze(sim1.x3_31)));                    % Plot angolo
    ylabel('angle theta(t)');
    grid on;
    
    title(tlo, "3 Risposta al disturbo (non-lineare), modello Simulink")

    % Plot sovrapposti Matlab - Simulink

    figure;
    tlo = tiledlayout(1, 2, 'TileSpacing','loose');
    
    nexttile;
    plot(sim1.tout,squeeze(sim1.x1_31),t_22_ODE,s_22_ODE);                        % Plot posizione
    legend("simulink","matlab",'Location','best')
    ylabel('position x(t)');
    grid on;
    
    nexttile;
    plot(sim1.tout,rad2deg(squeeze(sim1.x3_31)),t_22_ODE, rad2deg(theta_22_ODE)); % Plot angolo
    legend("simulink","matlab",'Location','best')
    ylabel('angle theta(t)');
    grid on;
    
    title(tlo, "3 Comparazione modello Simulink e soluzione Matlab")





% Task 4


% 4.2 ------ Risposta libera linearizzata alle condizioni iniziali

    t0_42 = 0; tf_42 = 1;                                                    % Intervallo di simulazione
    x0_42 = [0 ; 0 ; deg2rad(1) ; 0];                                        % Condizioni iniziali
    input_fun = @(t, x) IPend_no_input(t);                                   % Input nullo
    disturbance_fun = @(t,x) IPend_no_disturbance(t);                        % Disturbo nullo
    
    odefun_42 = @(t,x) IPend_f_lin(t,x,input_fun, disturbance_fun, IPend);   % Funzione di stato
    
    % Integrazione con EA con passo h=0.001
    
    h = 0.001;   
    [t_42_EA,x_42_EA] = ode_Euler_f(odefun_42,[t0_42 tf_42],x0_42,h);
    
    s_42_EA = x_42_EA(1,:);         % Vettore delle posizioni del carrello
    theta_42_EA = x_42_EA(3,:);     % Vettore degli angoli del pendolo
    
    % Integrazione con EI con passo h=0.001
    
    hEI_42 = 0.001;
    [t_42_EI,x_42_EI] = ode_Euler_b(odefun_42,[t0_42 tf_42],x0_42,hEI_42);
    
    s_42_EI = x_42_EI(1,:);         % Vettore delle posizioni del carrello
    theta_42_EI = x_42_EI(3,:);     % Vettore degli angoli del pendolo
    
    % Integrazione con ode45
    
    ODE_obj_42 = ode;
    ODE_obj_42.ODEFcn = odefun_42;
    
    ODE_obj_42.InitialValue = x0_42;
    ODE_obj_42.Solver = 'ode45';
    ODE_obj_42.RelativeTolerance = 1e-6;            % Tolleranza relativa
    ODE_obj_42.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
    ODEResults_obj_42 = solve(ODE_obj_42,t0_42,tf_42);
    t_42_ODE = ODEResults_obj_42.Time;     
    x_42_ODE = ODEResults_obj_42.Solution; 
    
    s_42_ODE = x_42_ODE(1,:);       % Vettore delle posizioni del carrello
    theta_42_ODE = x_42_ODE(3,:);   % Vettore degli angoli del pendolo
    
    % Plot di posizione e angolo per i tre solutori
    
        % % Plot angolo con i tre solutori
        figure;
        tlo = tiledlayout(1, 3, 'TileSpacing','loose');
        
        nexttile;
        plot(t_42_EA, rad2deg(theta_42_EA), 'LineWidth', 1);
        xlabel('t [s]');
        ylabel('\theta_{L} [deg] (EA)');
        grid on;
        
        nexttile;
        plot(t_42_EI, rad2deg(theta_42_EI), 'LineWidth', 1);
        xlabel('t [s]');
        ylabel('\theta_{L} [deg] (EI)');
        grid on;
        
        nexttile;
        plot(t_42_ODE, rad2deg(theta_42_ODE), 'LineWidth', 1);
        xlabel('t [s]');
        ylabel('\theta_{L} [deg] (ODE)');
        grid on;
        title(tlo, '4.2 Risposta libera (linearizzata): angolo \theta')
        
        % % Plot posizione con i tre solutori
        figure;
        tlo = tiledlayout(1, 3, 'TileSpacing','loose');
        
        nexttile;
        plot(t_42_EA, s_42_EA, 'LineWidth', 1);
        xlabel('t [s]');
        ylabel('x_{L} [m] (EA)');
        grid on;
        
        nexttile;
        plot(t_42_EI, s_42_EI, 'LineWidth', 1);
        xlabel('t [s]');
        ylabel('x_{L} [m] (EI)');
        grid on;
        
        nexttile;
        plot(t_42_ODE, s_42_ODE, 'LineWidth', 1);
        xlabel('t [s]');
        ylabel('x_{L} [m] (ODE)');
        grid on;
        title(tlo, '4.2 Risposta libera (linearizzata): posizione x')

        % % Plot dei passi di integrazione di ODE
    
        hvec_42 = [0; diff(t_42_ODE)'];
        
        figure();
        tlo = tiledlayout(1, 1, 'TileSpacing','loose');
        plot(1:length(t_42_ODE),hvec_42);
        xlabel('n');
        ylabel('h');
        grid on
        title(tlo, '4.2 Risposta libera (linearizzata): passo di integrazione di ODE')

% 4.3 ------ Errore di linearizzazione

    tspan = t0_42 : hEI_42 : tf_42;
    
    t_L     = t_42_EI;     t_NL = t_21_EI(1:max(size(t_L)));
    theta_L = theta_42_EI; theta_NL = theta_21_EI(1:max(size(theta_L)));  
    s_L     = s_42_EI;     s_NL    = s_21_EI(1:max(size(s_L)));     
    
    errore_theta_abs = abs(theta_NL - theta_L);                     % Errore assoluto sull'angolo
    errore_theta_rel = (abs(theta_NL - theta_L)./theta_NL);         % Errore relativo sull'angolo
    errore_s_abs = abs(s_NL - s_L);                                 % Errore assoluto sulla posizione
    errore_s_rel = (abs(s_NL - s_L)./s_NL);                         % Errore relativo sulla posizione
    
    % Setto un theta massimo di 2 gradi oltre il quale l'approssimazione per piccoli angoli non è più valida
    % e setto un errore massimo su theta dell'1%
    
    lin_fail = 0;
    iter = 0;
    tol_theta_deg = 2;
    tol_theta_perc = 1;
    
    % Calcolo l'istante in cui oltrepasso la soglia dei 2 gradi
    while lin_fail < tol_theta_deg
        iter = iter +1;
        lin_fail = rad2deg(theta_L(iter));
    end

    % Calcolo gli errori
    err_theta_abs_fail = rad2deg(errore_theta_abs(iter));
    err_abs_s_fail = errore_s_abs(iter);
    time_fail = iter * hEI_42;
    
    
    perc_1fail = 0;
    iter = 0;
    % Calcolo l'istante in cui supero un errore su theta dell'1%
    while perc_1fail < tol_theta_perc
        iter = iter +1;
        perc_1fail = errore_theta_rel(iter)*100;
    end

    % Calcolo i vallori degli errori
    time_1fail = iter * hEI_42;
    theta_1fail = rad2deg(theta_L(iter));
    errore_assoluto_theta_1fail = rad2deg(errore_theta_abs(iter));
    errore_assoluto_s_1fail = (errore_s_abs(iter));
    
    % Disp dei valori trovati
    fprintf("Istante in cui si raggiunge theta di 2 gradi: %.3f [s] \n a questo istante abbiamo:\n", time_fail);
    fprintf("\tErrore assoluto su x:  %d [m]\n\t Errore assoluto su theta:  %d [deg]\n\n", err_abs_s_fail, err_theta_abs_fail)
    fprintf("Istante in cui si raggiunge l'errore dell'1%%: %.3f [s]\n\n", time_1fail);
    fprintf("Errore assoluto di theta a t = %.3f [s]: %.3f [deg]\n\n", time_1fail, errore_assoluto_theta_1fail);
    fprintf("Errore assoluto di x a t = %.3f [s]: %.3hi [m]\n\n", time_1fail, errore_assoluto_s_1fail);
    fprintf("Posizione reale di theta a: %.3f [deg]\n\n", theta_1fail);
    
    % Plot degli errori sull'intervallo individuato
    figure;
    tlo_err = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(t_42_EI, s_42_EI, 'LineWidth', 2, 'Color', '#0072BD');
    hold on;
    plot(t_21_EI(1:1/h), s_21_EI(1:1/h), 'LineWidth', 1, 'LineStyle', '--', 'Color', 'r');
    xlabel('t [s]');
    ylabel('x [m]');
    title('Errore posizione del carrello', 'Interpreter','latex', 'FontSize', 16);
    grid on;
    legend('x_{L}', 'x_{NL}', 'FontSize', 12, 'Location', 'northwest');
    
    nexttile
    plot(t_42_EI, theta_42_EI, 'LineWidth', 2, 'Color', '#0072BD');
    hold on;
    plot(t_21_EI(1:1/h), theta_21_EI(1:1/h), 'LineWidth', 1, 'LineStyle', '--', 'Color', 'r');
    yline(theta_L(time_1fail/h), '--k', 'Errore del 1%', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
    xlabel('t [s]');
    ylabel('\theta [rad]');
    title('Errore $\theta$', 'Interpreter','latex', 'FontSize', 16);
    grid on;
    legend('\theta_{L}', '\theta_{NL}', 'FontSize', 12, 'Location', 'northwest')
    
    nexttile
    plot(t_NL, (errore_theta_rel)*100, 'LineWidth', 2, 'Color', '#D95319');
    hold on;
    yline(tol_theta_perc, '--k', 'Errore del 1%', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
    xlabel('t [s]');
    ylabel('$\frac{|\theta_{NL}-\theta_L|}{\theta_{NL}} \times 100$', 'Interpreter','latex');
    title('Errore percentuale su $\theta$', 'Interpreter','latex', 'FontSize', 16);
    grid on;
    title(tlo_err, '4.2 Errore di linearizzazione')

% 4.5 ------ Calcolo FdT e mappa di poli e zeri

    [G_theta_i, G_x_i, G_theta_d, G_x_d] = IPend_FdT(IPend);    % Calcolo FdT
    
    % Mappa poli e zeri
    figure();
    subplot(2,2,1); pzmap(G_theta_i); title('Mappa Poli-Zeri: G_{\theta i}[s]');
    subplot(2,2,2); pzmap(G_x_i); title('Mappa Poli-Zeri: G_{x i}[s]');
    subplot(2,2,3); pzmap(G_theta_d); title('Mappa Poli-Zeri: G_{\theta d}[s]');
    subplot(2,2,4); pzmap(G_x_d); title('Mappa Poli-Zeri: G_{x d}[s]');




% Task 5


% 5.6 ------ Risposta al disturbo rettangolare con controllore PD (sistema non-lineare senza attrito)

    t0_56 = 0; tf_56 = 50;                                              % Intervallo di simulazione
    x0_56 = [0 ; 0 ; 0 ; 0];                                            % Condizioni iniziali nulle
    
    omegan_56 = 8.25;                                                   % Pulsazione naturale desiderata
    xi_56 = 0.7;                                                        % Smorzamento desiderato
    PD = Reg_parameters(omegan_56, xi_56, IPend);                       % Coefficienti del PD calcolati da omegan e xi
    input_fun = @(t, x) IPend_PD_input(x, PD);                          % Input con controllo PD
    disturbance_fun = @(t,x) IPend_rect_disturbance(t, [1, 3], 1);      % Disturbo di ampiezza 1 nell'intervallo [1, 3]
    
    odefun_56 = @(t,x) IPend_f(t, x, input_fun, disturbance_fun, IPend, 'Frictionless');    % Funzione di stato frictionless

    % Integrazione con ode45
    
    ODE_obj_56 = ode;
    ODE_obj_56.ODEFcn = odefun_56;
    ODE_obj_56.InitialValue = x0_56;
    ODE_obj_56.Solver = 'ode45';
    ODE_obj_56.RelativeTolerance = 1e-6;            % Tolleranza relativa
    ODE_obj_56.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
    ODEResults_obj_56 = solve(ODE_obj_56,t0_56,tf_56);
    t_56_ODE = ODEResults_obj_56.Time;
    x_56_ODE = ODEResults_obj_56.Solution;
    
    s_56_ODE = x_56_ODE(1,:);           % Vettore delle posizioni del carrello
    theta_56_ODE = x_56_ODE(3,:);       % Vettore degli angoli del pendolo
    
    u_56_ODE = zeros(length(t_56_ODE), 1);
    for k = 1:length(t_56_ODE)
        u_56_ODE(k) = input_fun(t_56_ODE(k), x_56_ODE(:, k));
    end
    
    % Plot di posizione angolo e corrente
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(t_56_ODE, s_56_ODE, 'LineWidth', 1);                      % Posizione
    xlabel('t [s]');
    ylabel('x [m]');
    grid on;
    
    nexttile;
    plot(t_56_ODE, rad2deg(theta_56_ODE), 'LineWidth', 1);         % Angolo
    xlabel('t [s]');
    ylabel('\theta [deg]');
    grid on;
    
    nexttile;
    plot(t_56_ODE, u_56_ODE, 'LineWidth', 1);                       % Corrente
    xlabel('t [s]');
    ylabel('Corrente i [A]'); 
    grid on;
    title(tlo, '5.6 Risposta al disturbo con controllore PD (frictionless, non-lineare)');

% 5.7 ------ Risposta al disturbo rettangolare con controllore PD (sistema non-lineare con attrito)

    t0_57 = 0; tf_57 = 50;                 % Intervallo di simulazione
    x0_57 = [0 ; 0 ; 0 ; 0];               % Condizioni iniziali nulle
    
    odefun_57 = @(t,x) IPend_f(t, x, input_fun, disturbance_fun, IPend);    % Funzione di stato (input e disturbo invariati)
    
    % Integrazione con ode45
    
    ODE_obj_57 = ode;
    ODE_obj_57.ODEFcn = odefun_57;
    ODE_obj_57.InitialValue = x0_57;
    ODE_obj_57.Solver = 'ode45';
    ODE_obj_57.RelativeTolerance = 1e-6;            % Tolleranza relativa
    ODE_obj_57.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
    ODEResults_obj_57 = solve(ODE_obj_57,t0_57,tf_57);
    t_57_ODE = ODEResults_obj_57.Time;
    x_57_ODE = ODEResults_obj_57.Solution;
    
    s_57_ODE = x_57_ODE(1,:);           % Vettore delle posizioni del carrello
    theta_57_ODE = x_57_ODE(3,:);       % Vettore degli angoli del pendolo
    
    u_57_ODE = zeros(length(t_57_ODE), 1);
    for k = 1:length(t_57_ODE)
        u_57_ODE(k) = input_fun(t_57_ODE(k), x_57_ODE(:, k));
    end


    % Plot posizione, angolo e corrente
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(t_57_ODE, s_57_ODE, 'LineWidth', 1);                    % Plot posizione
    xlabel('t [s]');
    ylabel('x [m]');
    grid on;
    
    nexttile;
    plot(t_57_ODE, rad2deg(theta_57_ODE), 'LineWidth', 1);       % Plot angolo
    xlabel('t [s]');
    ylabel('$\theta$ [deg]', 'Interpreter','latex');
    grid on;
    
    nexttile;
    plot(t_57_ODE, u_57_ODE, 'LineWidth', 1);                    % Plot corrente
    xlabel('t [s]');
    ylabel('Corrente i [A]', 'Interpreter','latex'); 
    grid on;
    title(tlo, '5.7 Risposta al disturbo con controllore PD (attrito, non-lineare)'); 


% 5.11 ------ Risposta al disturbo rettangolare con controllore PID (sistema non-lineare)

    t0_511 = 0; tf_511 = 50;                                            % Intervallo di simulazione
    x0_511 = [0 ; 0 ; 0 ; 0 ; 0];                                       % Condizioni iniziali nulle
    
    omegan_511 = 8.25;                                                  % Pulsazione naturale desiderata
    xi_511 = 0.7;                                                       % Smorzamento desiderato
    disturbance_fun = @(t,x) IPend_rect_disturbance(t, [1, 3], 1);      % Disturbo di ampiezza 1 nell'intervallo [1, 3]
    
    
    % Comparazione di 3 PID con Ki diversi in un sistema frictionless

        % % Ciclo per generare i 3 PID e ODE_fun con Ki = {1,2,3}

        for i = 1:3
            PID = Reg_parameters(omegan_511, xi_511, IPend, i);   % Coefficienti del PID calcolati da omegan, xi e Ki
        
        if i == 1
            input_fun1  = @(t, x) IPend_PID_input(x, PID);              % Input con controllo PID
            odefun_511_fl = @(t,x) IPend_f(t, x, input_fun1, disturbance_fun, IPend,'Frictionless','ErrIntegral');    % Funzione di stato 
        elseif i == 2
            input_fun2  = @(t, x) IPend_PID_input(x, PID);              % Input con controllo PID
            odefun_511_fl = @(t,x) IPend_f(t, x, input_fun2, disturbance_fun, IPend,'Frictionless','ErrIntegral');    % Funzione di stato 
        elseif i == 3
            input_fun3  = @(t, x) IPend_PID_input(x, PID);              % Input con controllo PID
            odefun_511_fl = @(t,x) IPend_f(t, x, input_fun3, disturbance_fun, IPend,'Frictionless','ErrIntegral');    % Funzione di stato 
        end
    
        % % Integrazione con ode45 (sistema frictionless)
    
        ODE_obj_511_fl = ode;
        ODE_obj_511_fl.ODEFcn = odefun_511_fl;
        ODE_obj_511_fl.InitialValue = x0_511;
        ODE_obj_511_fl.Solver = 'ode45';
        ODE_obj_511_fl.RelativeTolerance = 1e-6;            % Tolleranza relativa
        ODE_obj_511_fl.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
        
        ODEResults_obj_511_fl = solve(ODE_obj_511_fl,t0_511,tf_511);
        x_511_ODE_fl = ODEResults_obj_511_fl.Solution;
        
        s_511_ODE_fl = x_511_ODE_fl(1,:);           % Vettore delle posizioni del carrello
        theta_511_ODE_fl = x_511_ODE_fl(3,:);       % Vettore degli angoli del pendolo
        
        if i == 1
            %Assegno tempi, posizioni e angoli per PID con Ki = 1
            t_511_ODE_fl_1 = ODEResults_obj_511_fl.Time;
            x_1 = x_511_ODE_fl;
            s_1 = s_511_ODE_fl;                   
            theta_1 = theta_511_ODE_fl;       
        elseif i == 2
            %Assegno tempi, posizioni e angoli per PID con Ki = 2
            t_511_ODE_fl_2 = ODEResults_obj_511_fl.Time;
            x_2 = x_511_ODE_fl;
            s_2 = s_511_ODE_fl;                   
            theta_2 = theta_511_ODE_fl;      
        elseif i == 3
            %Assegno tempi, posizioni e angoli per PID con Ki = 3
            t_511_ODE_fl_3 = ODEResults_obj_511_fl.Time;
            x_3 = x_511_ODE_fl;
            s_3 = s_511_ODE_fl;                   
            theta_3 = theta_511_ODE_fl;
        end

        end
    
        %Genero le correnti per il primo controllore
        u_511_ODE_fl_1 = zeros(length(t_511_ODE_fl_1), 1);
        for k = 1:length(t_511_ODE_fl_1)
            u_511_ODE_fl_1(k) = input_fun1(t_511_ODE_fl_1(k), x_1(:, k));
        end
        
        %Genero le correnti per il secondo controllore
        u_511_ODE_fl_2 = zeros(length(t_511_ODE_fl_2), 1);
        for k = 1:length(t_511_ODE_fl_2)
            u_511_ODE_fl_2(k) = input_fun2(t_511_ODE_fl_2(k), x_2(:, k));
        end
        
        %Genero le correnti per il terzo controllore
        u_511_ODE_fl_3 = zeros(length(t_511_ODE_fl_3), 1);
        for k = 1:length(t_511_ODE_fl_3)
            u_511_ODE_fl_3(k) = input_fun3(t_511_ODE_fl_3(k), x_3(:, k));
        end
    
        % % Plot posizione, angolo e corrente per i tre PID Frictionless

        figure;
        tlo = tiledlayout(1, 3, 'TileSpacing','loose');
        
        nexttile;
        hold on;
    
        % Posizione
        plot(t_511_ODE_fl_1, s_1, 'LineWidth', 1);                 %ki = 1
        plot(t_511_ODE_fl_2, s_2, 'LineWidth', 1);                 %ki = 2
        plot(t_511_ODE_fl_3, s_3, 'LineWidth', 1);                 %ki = 3
        xlabel('t [s]');
        ylabel('s [m]');
        legend('Ki = 1', 'Ki = 2', 'Ki = 3')
        grid on;
        
        nexttile;
        hold on;
    
        % Angolo
        plot(t_511_ODE_fl_1, rad2deg(theta_1), 'LineWidth', 1);     %ki = 1
        plot(t_511_ODE_fl_2, rad2deg(theta_2), 'LineWidth', 1);     %ki = 2
        plot(t_511_ODE_fl_3, rad2deg(theta_3), 'LineWidth', 1);     %ki = 3
        xlabel('t [s]');
        ylabel('\theta [deg]');
        legend('Ki = 1', 'Ki = 2', 'Ki = 3')
        grid on;
        
        nexttile;
        hold on;
        % Corrente
        plot(t_511_ODE_fl_1, u_511_ODE_fl_1, 'LineWidth', 1);       %ki = 1
        plot(t_511_ODE_fl_2, u_511_ODE_fl_2, 'LineWidth', 1);       %ki = 2
        plot(t_511_ODE_fl_3, u_511_ODE_fl_3, 'LineWidth', 1);       %ki = 3
        xlabel('t [s]');
        ylabel('Corrente i [A]'); 
        legend('Ki = 1', 'Ki = 2', 'Ki = 3', 'Location', 'southeast')
        grid on;
        title(tlo, '5.11 Risposta al disturbo con 3 controllori PID (Frictionless, non-lineare)');
    
    
    % Confronto del PID tra sistema frictionless e con attrito (Ki = 2)
        % % Integrazione con ode45

        PID = Reg_parameters(omegan_511, xi_511, IPend, 2);   % Coefficienti del PID calcolati da omegan, xi e Ki
        input_fun  = @(t, x) IPend_PID_input(x, PID);              % Input con controllo PID
        odefun_511 = @(t,x) IPend_f(t, x, input_fun, disturbance_fun, IPend,'ErrIntegral');    % Funzione di stato 
        
        ODE_obj_511 = ode;
        ODE_obj_511.ODEFcn = odefun_511;
        ODE_obj_511.InitialValue = x0_511;
        ODE_obj_511.Solver = 'ode45';
        ODE_obj_511.RelativeTolerance = 1e-6;            % Tolleranza relativa
        ODE_obj_511.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
        
        ODEResults_obj_511 = solve(ODE_obj_511,t0_511,tf_511);
        t_511_ODE = ODEResults_obj_511.Time;
        x_511_ODE = ODEResults_obj_511.Solution;
        
        s_511_ODE = x_511_ODE(1,:);           % Vettore delle posizioni del carrello
        theta_511_ODE = x_511_ODE(3,:);       % Vettore degli angoli del pendolo
        
        u_511_ODE = zeros(length(t_511_ODE), 1);
        for k = 1:length(t_511_ODE)
            u_511_ODE(k) = input_fun(t_511_ODE(k), x_511_ODE(:, k));
        end
    
        % % Plot sovrapposti del sistema con e senza attrito (Ki = 2)

        figure;
        tlo = tiledlayout(1, 3, 'TileSpacing','loose');
        
        nexttile;
        hold on;
        % Posizione
        plot(t_511_ODE, s_511_ODE, 'LineWidth', 1);                              %attrito
        plot(t_511_ODE_fl_2, s_2, 'LineWidth', 1, 'LineStyle','--');             %frictionless
        xlabel('t [s]');
        ylabel('s [m]');
        legend('Friction', 'Frictionless')
        grid on;
        
        nexttile;
        hold on;
        % Theta
        plot(t_511_ODE, rad2deg(theta_511_ODE), 'LineWidth', 1);                   %attrito
        plot(t_511_ODE_fl_2, rad2deg(theta_2), 'LineWidth', 1, 'LineStyle','--');  %frictionless
        xlabel('t [s]');
        ylabel('\theta [deg]');
        legend('Friction', 'Frictionless')
        grid on;
        
        nexttile;
        hold on;
        % Corrente
        plot(t_511_ODE, u_511_ODE, 'LineWidth', 1);                                 %attrito
        plot(t_511_ODE_fl_2, u_511_ODE_fl_2, 'LineWidth', 1, 'LineStyle','--');     %frictionless
        xlabel('t [s]');
        ylabel('Corrente i [A]'); 
        legend('Friction', 'Frictionless')
        grid on;
        title(tlo, '5.11 Risposta al disturbo con controllore PID (Ki = 2)');




% Task 6


% 6.1 ------ Controllabilità

    [A, B_u, B_d, C, D] = lin(IPend,'Frictionless');
    
    % Check sulla Controllabilità
    
    Co = ctrb(A,B_u);
    n = size(A,1);
    isControllable = (rank(Co) == n);
    
    if ~isControllable
        disp('Il sistema non è controllabile')
    else
        disp('Il sistema è controllabile')
    end

% 6.2 ------ Pole placement sul controllore
% 6.2.1 ------ Scelta poli controllorore


    % Pulsazione naturale e smorzamento dei poli desiderati
    xi_12 = 0.7; 
    xi_34 = 0.99; 
    
    fi= figure();
    figure(fi);
    tfi = tiledlayout(2, 2, 'TileSpacing','loose');
    ft= figure();
    figure(ft);
    tft = tiledlayout(2, 2, 'TileSpacing','loose');
    
    % Test sulla scelta dei poli (omega_n={3, 4, 5, 6})
    for k = 1:4
        omega_n_12= 2+k;
        omega_n_34 = 4*omega_n_12;
        
        % Costruzione dei poli  
        omega_d_12 = omega_n_12*sqrt(1-xi_12^2);
        omega_d_34 = omega_n_34*sqrt(1-xi_34^2);
        Re_pC_12 = xi_12*omega_n_12;
        Re_pC_34 = xi_34*omega_n_34;
        Im_pC_12 = omega_d_12;
        Im_pC_34 = omega_d_34;
        pC_1 = -Re_pC_12 + 1i*Im_pC_12;
        pC_2 = -Re_pC_12 - 1i*Im_pC_12;
        pC_3 = -Re_pC_34 + 1i*Im_pC_34;
        pC_4 = -Re_pC_34 - 1i*Im_pC_34;
        
        pC = [pC_1 pC_2 pC_3 pC_4];
    
        % Piazzamento dei poli (CONTROLLORE)
        K = place(A,B_u,pC);
    
        % Simulazioni in anello chiuso 
    
        t0_62 = 0; tf_62 = 50;                       % Intervallo di simulazione
        x0_real_62 = [0 ; 0 ; 0 ; 0];                % Condizoni iniziali nulle
        x0_stim_62= [0;0;0;0];                       % Stato stimato iniziale (imposto uguale a quello reale)
        x0_62 =[x0_real_62;x0_stim_62];              % Vettore di stato iniziale completo
        disturbance_fun = @(t) IPend_rect_disturbance(t, [1, 100], 1);
        ode_fun = @(t,x) IPend_f_DC(t, x, K, [], disturbance_fun, IPend, 'Frictionless','NoObs');
        
        % Integrazione con ode45
    
        ODE_obj_62 = ode;
        ODE_obj_62.ODEFcn = ode_fun;
        ODE_obj_62.InitialValue = x0_62;
        ODE_obj_62.Solver = 'ode45';
        ODE_obj_62.RelativeTolerance = 1e-6;            % Tolleranza relativa
        ODE_obj_62.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
        ODEResults_obj_62 = solve(ODE_obj_62,t0_62,tf_62);
        t_62_ODE = ODEResults_obj_62.Time;
        x_62_ODE = ODEResults_obj_62.Solution;
        
     
         % Ricostruzione stati
         x_stimata = x_62_ODE(5:8, :);
         i = -K*x_stimata;
    
     
         % Plot dei risultati sovrapposti
         figure(fi);
    
         nexttile;
         plot(t_62_ODE,i,'linewidth',1);
         hold on;
         [imax,idx] = max(abs(i));
         plot(t_62_ODE(idx), i(idx), '.','MarkerSize',10)
         yline(i(idx), '--r', sprintf('i_{max} = %.3f', imax), 'LineWidth', 1.5, 'FontSize', 10);
         grid on;
         title(['\omega_n = ' num2str(omega_n_12)]);
         xlabel('t [s]');
         ylabel('i [A]');
        
    
         figure(ft);
         nexttile;
         plot(t_62_ODE,rad2deg(x_62_ODE(3,:)),'linewidth',1);
         hold on;
         [tmax,idt] = min(rad2deg(x_62_ODE(3,:)));
         plot(t_62_ODE(idt), tmax, '.','MarkerSize',10)
         yline(tmax, '--r', sprintf('theta = %.3f', tmax), 'LineWidth', 1.5, 'FontSize', 10);
         grid on;
         title(['\omega_n = ' num2str(omega_n_12)]);
         xlabel('t [s]');
         ylabel('\theta_{NL} [deg]');
    
         % Riquadro per le componenti di K
          K_str = num2str(K, '%.2f   '); 
          testo_riquadro = {'Matrice K:', K_str};
          text(0.05, 0.95, testo_riquadro, ...
            'Units', 'normalized', ...           
            'VerticalAlignment', 'top', ...      
            'HorizontalAlignment', 'left', ...   
            'BackgroundColor', 'white', ...      
            'EdgeColor', '#AAAAAA', ...          
            'Margin', 5, ...                     
            'FontSize', 9, ...
            'FontName', 'Courier');              
    
    end

%6.2.2 ------- Risposta del sistema con i poli scelti

    % Pulsazione naturale e smorzamento dei poli desiderati
    xi_12 = 0.7; 
    xi_34 = 0.99; 
    omega_n_12 = 4; 
    omega_n_34 = 16; 
    
    % Costruzione dei poli  
    omega_d_12 = omega_n_12*sqrt(1-xi_12^2);
    omega_d_34 = omega_n_34*sqrt(1-xi_34^2);
    Re_pC_12 = xi_12*omega_n_12;
    Re_pC_34 = xi_34*omega_n_34;
    Im_pC_12 = omega_d_12;
    Im_pC_34 = omega_d_34;
    pC_1 = -Re_pC_12 + 1i*Im_pC_12;
    pC_2 = -Re_pC_12 - 1i*Im_pC_12;
    pC_3 = -Re_pC_34 + 1i*Im_pC_34;
    pC_4 = -Re_pC_34 - 1i*Im_pC_34;
    
    pC = [pC_1 pC_2 pC_3 pC_4];
    
    % Piazzamento dei poli (CONTROLLORE)
    K = place(A,B_u,pC);
    
    t0_62_2 = 0; tf_62_2 = 50;                     % Intervallo di simulazione
    x0_real_62_2 = [0 ; 0 ; 0 ; 0];                % Condizoni iniziali nulle
    x0_stim_62_2= [0;0;0;0];                       % Stato stimato iniziale (imposto uguale a quello reale)
    x0_62_2 =[x0_real_62_2;x0_stim_62_2];          % Vettore di stato iniziale completo
    
    disturbance_fun = @(t) IPend_rect_disturbance(t, [1, 3], 1);
    
    ode_fun = @(t,x) IPend_f_DC(t, x, K, [], disturbance_fun, IPend, 'Frictionless','NoObs');
    
    % Integrazione con ode45
    
    ODE_obj_62_2 = ode;
    ODE_obj_62_2.ODEFcn = ode_fun;
    ODE_obj_62_2.InitialValue = x0_62_2;
    ODE_obj_62_2.Solver = 'ode45';
    ODE_obj_62_2.RelativeTolerance = 1e-6;            % Tolleranza relativa
    ODE_obj_62_2.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
    ODEResults_obj_62_2 = solve(ODE_obj_62_2,t0_62_2,tf_62_2);
    t_62_2_ODE = ODEResults_obj_62_2.Time;
    x_62_2_ODE = ODEResults_obj_62_2.Solution;
    
    % Plot dei risultati
        
        % % Ricostruzione degli stati
        x_reale = x_62_2_ODE(1:4, :);
        x_stimata = x_62_2_ODE(5:8, :);
        
        y = C*x_reale;
        i = -K*x_stimata;
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(t_62_2_ODE, y(1,:), 'LineWidth', 1)                         % Posizione
    xlabel('t [s]'); ylabel('x_{NL} [m]');
    title('$x$', 'Interpreter','latex')
    grid on;
    
    nexttile;
    plot(t_62_2_ODE, rad2deg(y(2,:)), 'LineWidth', 1);                % Angolo
    xlabel('t [s]'); ylabel('\theta_{NL} [deg]');
    title('$\theta$', 'Interpreter','latex')
    grid on;
    
    nexttile;
    plot(t_62_2_ODE, i, 'LineWidth', 1);                              % Corrente
    xlabel('t [s]'); ylabel('Intensità di i [A]');
    title('Corrente', 'Interpreter','latex')
    grid on;
    title(tlo, '6.2 Risposta del compensatore al disturbo')

% 6.3 ------ Osservabilità

    % Check Osservabilità con uscita x e theta
    
    Ob = obsv(A,C);
    n = size(A,1);
    isObservable = (rank(Ob) == n);
    if ~isObservable
        disp("Il sistema con uscita x e theta non è osservabile")
    else
        disp("Il sistema con uscita x e theta è osservabile")
    end

% 6.4 ------ Pole placement sull'osservatore

    % Pulsazione naturale e smorzamento dei poli desiderati
    xi_12_Obs = 0.7; 
    xi_34_Obs = 0.99; 
    omega_n_12_Obs = 2.5*omega_n_12; 
    omega_n_34_Obs = 2.5*omega_n_34; 
    
    % Costruzione dei poli
    omega_d_12_Obs = omega_n_12_Obs*sqrt(1-xi_12_Obs^2);
    omega_d_34_Obs = omega_n_34_Obs*sqrt(1-xi_34_Obs^2);
    Re_pO_12 = xi_12_Obs*omega_n_12_Obs;
    Re_pO_34 = xi_34_Obs*omega_n_34_Obs;
    Im_pO_12 = omega_d_12_Obs;
    Im_pO_34 = omega_d_34_Obs;
    pO_1 = -Re_pO_12 + 1i*Im_pO_12;
    pO_2 = -Re_pO_12 - 1i*Im_pO_12;
    pO_3 = -Re_pO_34 + 1i*Im_pO_34;
    pO_4 = -Re_pO_34 - 1i*Im_pO_34;
    pO = [pO_1 pO_2 pO_3 pO_4];
    
    % Piazzamento dei poli (OSSERVATORE)
    LT = place(A',C',pO);
    L = LT';

% 6.5 ------ Simulazioni in anello chiuso del compensatore dinamico

    t0_65 = 0; tf_65 = 50;                       % Intervallo di simulazione
    x0_real_65 = [0 ; 0 ; 0 ; 0];                % Condizoni iniziali nulle
    x0_stim_65= [0;0;0;0];                       % Stato stimato iniziale (imposto uguale a quello reale)
    x0_65 =[x0_real_65;x0_stim_65];              % Vettore di stato iniziale completo
    
    disturbance_fun = @(t) IPend_rect_disturbance(t, [1, 3], 1);
    
    ode_fun = @(t,x) IPend_f_DC(t, x, K, L, disturbance_fun, IPend, 'Frictionless');
    
    % Integrazione con ode45
    
    ODE_obj_65 = ode;
    ODE_obj_65.ODEFcn = ode_fun;
    ODE_obj_65.InitialValue = x0_65;
    ODE_obj_65.Solver = 'ode45';
    ODE_obj_65.RelativeTolerance = 1e-6;            % Tolleranza relativa
    ODE_obj_65.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
    ODEResults_obj_65 = solve(ODE_obj_65,t0_65,tf_65);
    t_65_ODE = ODEResults_obj_65.Time;
    x_65_ODE = ODEResults_obj_65.Solution;
    
    % Risposta allo scalino
    
    disturbance_fun = @(t) IPend_step_disturbance(t, 1, 1);
    
    ode_fun = @(t,x) IPend_f_DC(t, x, K, L, disturbance_fun, IPend, 'Frictionless');
    
    ODE_obj_65_2 = ode;
    ODE_obj_65_2.ODEFcn = ode_fun;
    ODE_obj_65_2.InitialValue = x0_65;
    ODE_obj_65_2.Solver = 'ode45';
    ODE_obj_65_2.RelativeTolerance = 1e-6;            % Tolleranza relativa
    ODE_obj_65_2.AbsoluteTolerance = 1e-12;           % Tolleranza assoluta
    
    ODEResults_obj_65_2 = solve(ODE_obj_65_2,t0_65,tf_65);
    t_65_2_ODE = ODEResults_obj_65_2.Time;
    x_65_2_ODE = ODEResults_obj_65_2.Solution;
    
    % Ricostruzione degli stati
    
    x_reale = x_65_ODE(1:4, :);
    x_stimata = x_65_ODE(5:8, :);
    y = C*x_reale;
    i = -K*x_stimata;
    
    x_reale_65_2 = x_65_2_ODE(1:4, :);
    x_stimata_65_2 = x_65_2_ODE(5:8, :);
    y_65_2 = C*x_reale_65_2;
    i_65_2 = -K*x_stimata_65_2;
    
    % Plot dei risultati sovrapposti
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    hold on;
    plot(t_65_ODE, y(1,:), 'LineWidth', 1)                             % Posizione, disturbo rettangolare
    plot(t_65_2_ODE, y_65_2(1,:),'--', 'LineWidth', 1)                 % Posizione, disturbo a scalino
    legend('Disturbo rect(1, 3)','Disturbo step');
    title('$x$ ', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('x_{NL} [m]');
    grid on;
    
    nexttile;
    hold on;
    plot(t_65_ODE, rad2deg(y(2,:)), 'LineWidth', 1);                    % Angolo, disturbo rettangolare
    plot(t_65_2_ODE, rad2deg(y_65_2(2,:)),'--', 'LineWidth', 1);        % Angolo, disturbo a scalino
    legend('Disturbo rect(1, 3)','Disturbo step');
    title('$\theta$ ', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('\theta_{NL} [deg]');
    grid on;
    
    nexttile;
    hold on;
    plot(t_65_ODE, i, 'LineWidth', 1);                                  % Corrente, disturbo rettangolare
    plot(t_65_2_ODE, i_65_2,'--', 'LineWidth', 1);                      % Corrente, disturbo a scalino
    legend('Disturbo rect(1, 3)','Disturbo step');
    title('Corrente', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('Intensità di i [A]');
    grid on;
    
    title(tlo, "6.5 Risposta del compensatore al disturbo (frictionless)")


    % Plot dell'errore dell'osservatore
    
    errore_osservatore =  x_reale -x_stimata ;
    
    figure;
    tlo = tiledlayout(2, 2, 'TileSpacing','loose');
    
    nexttile;
    plot(t_65_ODE, errore_osservatore(1,:), 'LineWidth', 1);                   % Errore posizione
    xlabel('t [s]'); ylabel("Err x [m]");
    grid on;
    
    nexttile;
    plot(t_65_ODE, errore_osservatore(2,:), 'LineWidth', 1);                   % Errore velocità
    xlabel('t [s]'); ylabel("Err x-dot [m/s]");
    grid on;
    
    nexttile;
    plot(t_65_ODE, rad2deg(errore_osservatore(3,:)), 'LineWidth', 1);           % Errore angolo
    xlabel('t [s]'); ylabel("Err \theta [deg]");
    grid on;
    
    nexttile;
    plot(t_65_ODE, rad2deg(errore_osservatore(4,:)), 'LineWidth', 1);           % Errore velocità angolare
    xlabel('t [s]'); ylabel("Err \theta-dot [deg/s]");
    grid on;
    title(tlo, "6.5 Errore sulla stima dello stato dell'osservatore (frictionless)")

% 6.6 ------ Modello Simulink del compensatore dinamico

    x0_stato = [0 0 0 0]';
    x0_obs = [0 0 0 0]';
    
    % Run del modello simulink
    sim2 = sim("Model_06_01_2.slx");
    x_stato66 = squeeze(sim2.x_stato66)';
    x_obs66 = squeeze(sim2.x_obs66)';
    u_66 =squeeze(sim2.u66);
    
    
    % Plot andamento stato nel tempo
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    plot(sim2.tout, x_stato66(1,:), 'LineWidth', 1)                      % Posizione
    title('$x$ ', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('x_{NL} [m]');
    grid on;
    
    nexttile;
    plot(sim2.tout, rad2deg(x_stato66(3,:)), 'LineWidth', 1);            % Angolo
    title('$\theta$ ', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('\theta_{NL} [deg]');
    grid on;
    
    nexttile;
    plot(sim2.tout, u_66, 'LineWidth', 1);                               % Corrente
    title('Corrente', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('Intensità di i [A]');
    grid on;
    title(tlo, '6.6 Risposta del compensatore al disturbo (frictionless) SIMULINK')

    % Plot sovrapposto con 6.5
    
    figure;
    tlo = tiledlayout(1, 3, 'TileSpacing','loose');
    
    nexttile;
    hold on;

    %posizioni
    plot(sim2.tout, x_stato66(1,:), 'LineWidth', 1)
    plot(t_65_ODE, y(1,:),'--r', 'LineWidth', 1)
    title('$x$ ', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('x_{NL} [m]');
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    grid on;
    
    nexttile;
    hold on;

    %angoli
    plot(sim2.tout, rad2deg(x_stato66(3,:)), 'LineWidth', 1);
    plot(t_65_ODE, rad2deg(y(2,:)),'--r', 'LineWidth', 1);
    title('$\theta$ ', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('\theta_{NL} [deg]');
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    grid on;
    
    nexttile;
    hold on;

    %correnti
    plot(sim2.tout, u_66, 'LineWidth', 1);
    plot(t_65_ODE, i,'--r', 'LineWidth', 1);
    title('$Corrente$', 'Interpreter', 'latex','FontSize', 14);
    xlabel('t [s]'); ylabel('i [A]');
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    grid on;
    title(tlo, 'Comparazione soluzione Simulink-Matlab')
    
    % Plot errrore sovrapposto
    
    errore_osservatore66 = squeeze(sim2.err_66)';
    
    figure;
    tlo = tiledlayout(2, 2, 'TileSpacing','loose');
    
    nexttile;
    hold on;

    %errore sulla posizione
    plot(sim2.tout, errore_osservatore66(1,:), 'LineWidth', 1);
    plot(t_65_ODE, errore_osservatore(1,:),'--r', 'LineWidth', 1);
    xlabel('t [s]'); 
    title('Errore su $x(t)$', 'Interpreter', 'latex');
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    grid on;
    
    nexttile;
    hold on;

    %errore sulla velocità
    plot(sim2.tout, errore_osservatore66(2,:), 'LineWidth', 1);
    plot(t_65_ODE, errore_osservatore(2,:),'--r', 'LineWidth', 1);
    xlabel('t [s]'); 
    title('Errore su $\dot{x}(t)$', 'Interpreter', 'latex');
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    grid on;
    
    nexttile;
    hold on;

    %errore sull'angolo
    plot(sim2.tout, rad2deg(errore_osservatore66(3,:)), 'LineWidth', 1);
    plot(t_65_ODE, rad2deg(errore_osservatore(3,:)),'--r', 'LineWidth', 1);
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    xlabel('t [s]'); 
    title('Errore su $\theta(t)$', 'Interpreter', 'latex');
    grid on;
    
    nexttile;
    hold on;

    %errore sulla velocità angolare
    plot(sim2.tout, rad2deg(errore_osservatore66(4,:)), 'LineWidth', 1);
    plot(t_65_ODE, rad2deg(errore_osservatore(4,:)),'--r', 'LineWidth', 1);
    legend('Simulink','Matlab','Interpreter','latex','Location','best');
    title('Errore su $\dot{\theta}(t)$', 'Interpreter', 'latex');
    xlabel('t [s]'); 
    grid on;
    title(tlo, "6.6 Errore sulla stima dello stato dell'osservatore (frictionless), modello Simulink")




% Task 7

    % Matrici del sistema con dinamica motore
    [A_mot, B_u_mot, B_d_mot, C_mot, D_mot] = lin(IPend,'Frictionless', 'Motor');
    
    % Check sulla Controllabilità
    Co_mot = ctrb(A_mot, B_u_mot);
    n_mot = size(A_mot, 1);
    isControllable_mot = (rank(Co_mot) == n_mot);
    
    % Check Osservabilità
    Ob_mot = obsv(A_mot, C_mot);
    isOsservabile_mot = (rank(Ob_mot) == n_mot);
    
    % Poli Desiderati (CONTROLLORE)
    xi_12 = 0.7; 
    xi_34 = 0.99; 
    omega_n_12 = 4;
    omega_n_34 = 16; 
    
    omega_d_12 = omega_n_12*sqrt(1-xi_12^2);
    omega_d_34 = omega_n_34*sqrt(1-xi_34^2);
    Re_pC_12 = xi_12*omega_n_12;
    Re_pC_34 = xi_34*omega_n_34;
    Im_pC_12 = omega_d_12;
    Im_pC_34 = omega_d_34;
    
    pC_1 = -Re_pC_12 + 1i*Im_pC_12;
    pC_2 = -Re_pC_12 - 1i*Im_pC_12;
    pC_3 = -Re_pC_34 + 1i*Im_pC_34;
    pC_4 = -Re_pC_34 - 1i*Im_pC_34;
     
    pC_mot_part = [pC_1 pC_2 pC_3 pC_4];
    
    % Poli Desiderati (OSSERVATORE)
    xi_12_Obs = 0.7; 
    xi_34_Obs = 0.99; 
    omega_n_12_Obs = omega_n_12*2.5;
    omega_n_34_Obs = omega_n_34*2.5;
    
    omega_d_12_Obs = omega_n_12_Obs*sqrt(1-xi_12_Obs^2);
    omega_d_34_Obs = omega_n_34_Obs*sqrt(1-xi_34_Obs^2);
    Re_pO_12 = xi_12_Obs*omega_n_12_Obs;
    Re_pO_34 = xi_34_Obs*omega_n_34_Obs;
    Im_pO_12 = omega_d_12_Obs;
    Im_pO_34 = omega_d_34_Obs;
    
    pO_1 = -Re_pO_12 + 1i*Im_pO_12;
    pO_2 = -Re_pO_12 - 1i*Im_pO_12;
    pO_3 = -Re_pO_34 + 1i*Im_pO_34;
    pO_4 = -Re_pO_34 - 1i*Im_pO_34;                            
    
    pO_mot_part = [pO_1 pO_2 pO_3 pO_4];
    
    % Poli aggiuntivi da testare
    pC_n = [-3, -5, -7];
    
    f1=figure;
    tlo1 = tiledlayout(2,2, 'TileSpacing','loose');
    f2=figure;
    tlo2 = tiledlayout(1,1, 'TileSpacing','loose');
    
        % %Ciclo per testare diverse scelte del nuovo polo

        for k=1:3
            
            % Nuovo polo controllore e osservatore
            pC_5 = pC_n(k);
            pO_5 = pC_5*2.5;
        
            % Piazzamento Poli (CONTROLLORE)
            K_mot = place(A_mot, B_u_mot, [pC_mot_part, pC_5]);
            
            % Piazzamento Poli (OSSERVATORE)
            LT_mot = place(A_mot', C_mot', [pO_mot_part, pO_5]);
            L_mot = LT_mot';
            
            % Integrazione con ode45
            t0_7 = 0; tf_7 = 50;                                              % Condizioni iniziali
            x0_real_7 = [0 ; 0 ; 0 ; 0 ; 0];                                  % Condizioni iniziali dell'osservatore
            x0_stim_7 = [0 ; 0 ; 0 ; 0 ; 0];
            x0_7 = [x0_real_7 ; x0_stim_7];
            disturbance_fun = @(t) IPend_rect_disturbance(t, [1, 3], 1);      % Disturbo rettangolare di ampiezza 1 su [1, 3]
            
            ode_fun_7 = @(t,x) IPend_f_DC(t, x, K_mot, L_mot, disturbance_fun, IPend, 'Frictionless', 'Motor');    % Funzione di stato
        
            ODE_obj_7 = ode;
            ODE_obj_7.ODEFcn = ode_fun_7;
            
            ODE_obj_7.InitialValue = x0_7;
            ODE_obj_7.Solver = 'ode45';
            ODE_obj_7.RelativeTolerance = 1e-6; 
            ODE_obj_7.AbsoluteTolerance = 1e-12;
            
            ODEResults_obj_7 = solve(ODE_obj_7, t0_7, tf_7);
            t_7_ODE = ODEResults_obj_7.Time;
            x_7_ODE = ODEResults_obj_7.Solution;
            
            % Salva i risultati per il polo preferito
            if pC_5==-5
                t_7_ODE_def =t_7_ODE;
                x_7_ODE_def =x_7_ODE;
                K_mot_def = K_mot;
            end
        
            % Estrazione stati
            x_reale = x_7_ODE(1:5, :);
            x_stimata = x_7_ODE(6:10, :);
            y_mot = C_mot * x_reale;
            v_controllo = -K_mot * x_stimata;
            i_reale = x_reale(5,:);
        
            % Plot delle dinamiche principali
            figure(f1)
            nexttile(1);
            hold on
            plot(t_7_ODE, y_mot(1,:), 'LineWidth', 1);
            xlabel('t [s]'); ylabel('x_{NL} [m]');
            grid on;
        
            nexttile(2);
            hold on
            plot(t_7_ODE, rad2deg(y_mot(2,:)), 'LineWidth', 1);
            xlabel('t [s]'); ylabel('\theta_{NL} [deg]');
            grid on;
            
            nexttile(3);
            hold on
            plot(t_7_ODE, i_reale, 'LineWidth', 1);
            xlabel('t [s]'); ylabel('Intensità di corrente [A]');
            grid on;
            
            nexttile(4);
            hold on
            plot(t_7_ODE, v_controllo, 'LineWidth', 1);
            xlabel('t [s]'); ylabel('Tensione di controllo [V]');
            grid on;
            
            % Plot Errore Osservatore
            figure(f2)
            errore_osservatore = x_reale - x_stimata;
            hold on
            plot(t_7_ODE, rad2deg(errore_osservatore(4,:)), 'LineWidth', 1);
            xlabel('t [s]'); ylabel('Err \theta-dot [deg/s]');
            grid on;
        end
    
        % % Plot sovrapposti, con confronto con il controllo ideale
        figure(f1)
        nexttile(1); plot(t_65_ODE, y(1,:), 'LineWidth', 1, 'LineStyle', '--', 'Color', 'k'); legend("p_n=-3", "p_n=-5", "p_n=-7", "Ideale")
        nexttile(2); plot(t_65_ODE, rad2deg(y(2,:)), 'LineWidth', 1, 'LineStyle', '--', 'Color', 'k'); legend("p_n=-3", "p_n=-5", "p_n=-7", "Ideale")
        nexttile(3); plot(t_65_ODE, i, 'LineWidth', 1, 'LineStyle', '--', 'Color', 'k'); legend("p_n=-3", "p_n=-5", "p_n=-7", "Ideale")
        nexttile(4); legend("p_n=-3", "p_n=-5", "p_n=-7")
    
    figure(f2)
    legend("p_n=-3", "p_n=-5", "p_n=-7")
    
    title(tlo1, "7 Confronto sul polo aggiuntivo per la dinamica del motore")
    title(tlo2, "Errore di osservazione su $\dot{\theta}$ variando $p_n$", 'Interpreter', 'latex')

% ---- Risposta del sistema con i poli scelti

    % Ricostruzione degli stati
    x_reale = x_7_ODE_def(1:5, :);
    x_stimata = x_7_ODE_def(6:10, :);
    y_mot = C_mot * x_reale;
    v_controllo = -K_mot_def * x_stimata;
    i_reale = x_reale(5,:);
    
    figure();
    tlo = tiledlayout(2, 2, 'TileSpacing', 'Loose');

    nexttile(1);
    hold on
    plot(t_7_ODE_def, y_mot(1,:), 'LineWidth', 1);             % Posizione
    xlabel('t [s]'); ylabel('x_{NL} [m]');
    grid on;

    nexttile(2);
    hold on
    plot(t_7_ODE_def, rad2deg(y_mot(2,:)), 'LineWidth', 1);    % Angolo
    xlabel('t [s]'); ylabel('\theta_{NL} [deg]');
    grid on;
    
    nexttile(3);
    hold on
    plot(t_7_ODE_def, i_reale, 'LineWidth', 1);                % Corrente
    xlabel('t [s]'); ylabel('Intensità di corrente [A]');
    grid on;
    
    nexttile(4);
    hold on
    plot(t_7_ODE_def, v_controllo, 'LineWidth', 1);            % Tensione
    xlabel('t [s]'); ylabel('Tensione di controllo [V]');
    grid on;
    title(tlo, "7 Risposta al disturbo col compensatore dinamico scelto (frictionless, dinamica motore)")

    % Plot Errore Osservatore
    errore_osservatore = x_reale - x_stimata;
    
    figure();
    tlo = tiledlayout(2,2); 
    
    nexttile;
    plot(t_7_ODE_def, errore_osservatore(1,:), 'LineWidth', 1);                %errore su x
    xlabel('t [s]'); ylabel('Err x [m]');
    grid on;
    
    nexttile;
    plot(t_7_ODE_def, errore_osservatore(2,:), 'LineWidth', 1);                %errore su xdot
    xlabel('t [s]'); ylabel('Err x-dot [m/s]');
    grid on;
    
    nexttile;
    plot(t_7_ODE_def, rad2deg(errore_osservatore(3,:)), 'LineWidth', 1);       %errore su theta
    xlabel('t [s]'); ylabel('Err \theta [deg]');
    grid on;
    
    nexttile;
    plot(t_7_ODE_def, rad2deg(errore_osservatore(4,:)), 'LineWidth', 1);       %errore su thetadot
    xlabel('t [s]'); ylabel('Err \theta-dot [deg/s]');
    grid on;
    
    title(tlo, "7 Errore sulla stima dello stato dell'osservatore col compensatore scelto (frictionless, dinamica motore)")




%% FUNCTIONS 

function xdot = IPend_f(t, x, input_fun, disturbance_fun, IPend, varargin)


    % xdot = IPend_f(t, x, input_fun, disturbance_fun, IPend, varargin)
    % Funzione di stato del sistema pendolo inverso; restituisce la
    % derivata del vettore di stato del sistema
    %
    % INPUT
    % t                 istante corrente
    % x                 vettore di stato corrente
    % input_fun         funzione di ingresso desiderato  @(t, x)
    % disturbance_fun   funzione di ingresso di disturbo @(t, x)
    % IPend             struct dei parametri del sistema
    % varargin           
    %   'Frictionless'  flag per selezionare il sistema senza attrito
    %   'ErrIntegral'   flag per calcolare l'integrale dell'errore su theta
    %
    % OUTPUT
    % xdot              derivata del vettore di stato
    %   [ xdot1;
    %     xdot2;
    %     xdot3;
    %     xdot4;
    %     e_theta ]
    

    
    M  = IPend.M;
    g  = IPend.g;
    kt = IPend.kt;
    r  = IPend.r;
    I0 = IPend.I0;
    I1 = IPend.I1;
    I2 = IPend.I2;
    alpha0 = IPend.alpha0;
    alpha1 = IPend.alpha1;
    
    u = input_fun(t, x);
    d = disturbance_fun(t); 

    if ismember('Frictionless', varargin)
        c=0;
        b=0;
    else
        c=IPend.c;
        b=IPend.b;
    end

    x2 = x(2);
    x3 = x(3);
    x4 = x(4);
    
    % Equazioni in forma di stato
    xdot1 = x2;
    xdot2 = (1/((M+I0)*I2 - I1^2*cos(x3)^2)) * (-c*I2*x2 + I1^2*g*sin(x3)*cos(x3)-b*I1*cos(x3)*x4 - I1*I2*sin(x3)* x4^2 + (kt/r)*I2*u + (- alpha0*I2 + alpha1*I1*cos(x3)^2)*d);
    xdot3 = x4;
    xdot4 = (1/((M+I0)*I2 - I1^2*cos(x3)^2)) * (-c*I1*cos(x3) * x2 + (M+I0) * I1 * g * sin(x3) - b * (M+I0) * x4 - I1^2 * sin(x3)*cos(x3)*x4^2 + (kt/r)*I1*cos(x3)*u + (- alpha0*I1*cos(x3) + alpha1 * (M+I0) * cos(x3)) * d);
    
    xdot = [xdot1 ; xdot2 ; xdot3 ; xdot4];
    
    % Se richiesto, calcola lo stato e_theta per avere a disposizione
    % l'integrale dell'errore
    if ismember('ErrIntegral', varargin)
        e_theta = x3;
        xdot = [xdot; e_theta];
    end

end

function xdot_ext = IPend_f_DC(t, x, K, L, disturbance_fun, IPend, varargin) 
    
    % xdot_ext = IPend_f_DC(t, x, K, L, disturbance_fun, IPend, varargin)
    % Funzione di stato del sistema pendolo inverso con compensatore dinamico;
    % restituisce la derivata del vettore di stato del sistema e del
    % vettore di stato stimato dall'osservatore

    % INPUT
    % t                 istante corrente
    % x                 vettore di stato corrente
    % input_fun         funzione di ingresso desiderato  @(t, x)
    % disturbance_fun   funzione di ingresso di disturbo @(t, x)
    % IPend             struct dei parametri del sistema
    % varargin           
    %   'Frictionless'     flag per selezionare il sistema senza attrito
    %   'NoObs'            flag per selezionare il controllore senza osservatore
    %   'Motor'            flag per selezionare il sistema con la dinamica del motore


    % OUTPUT
    % xdot_ext          derivata del vettore di stato
    %   [ xdot1;
    %     xdot2;
    %     xdot3;
    %     xdot4;
    %     (i_dot);
    %     xdot1_stim;
    %     xdot2_stim;
    %     xdot3_stim;
    %     xdot4_stim;
    %     (i_dot_stim)]
    %
    
    % Ricavo i parametri di IPend
    M  = IPend.M;
    g  = IPend.g;
    kt = IPend.kt;
    r  = IPend.r;
    I0 = IPend.I0;
    I1 = IPend.I1;
    I2 = IPend.I2;
    alpha0 = IPend.alpha0;
    alpha1 = IPend.alpha1;

    d = disturbance_fun(t);

    
    if ismember('Motor', varargin)

        if ismember('Frictionless', varargin)
            [A, B_u, ~, C, ~] = lin(IPend, 'Frictionless', 'Motor');
            c = 0;
            b = 0;
        else
            [A, B_u, ~, C, ~] = lin(IPend, 'Motor');
            c  = IPend.c;
            b  = IPend.b;
        end
    
        n=5;            % Ordine del sistema con dinamica del motore
    
        x_stato = x(1:n);               % Stato reale;
        x_stimato = x(n+1 : 2*n);       % Stato stimato
        
        x2 = x_stato(2);
        x3 = x_stato(3);
        x4 = x_stato(4);
        i_mot = x_stato(5);             % Quinto stato: corrente al motore
        u = -K*x_stimato;               % Ingresso (tensione)
    
        % Parametri Elettrici
        R_mot = IPend.R_mot;
        L_mot = IPend.L_mot; 
        ke = IPend.ke;
        
        % Equazioni in forma di stato con dinamica elettrica
        xdot1 = x2;
        xdot2 = (1/((M+I0)*I2 - I1^2*cos(x3)^2)) * (-c*I2*x2 + I1^2*g*sin(x3)*cos(x3)-b*I1*cos(x3)*x4 - I1*I2*sin(x3)* x4^2 + (kt/r)*I2*i_mot + (- alpha0*I2 + alpha1*I1*cos(x3)^2)*d);
        xdot3 = x4;
        xdot4 = (1/((M+I0)*I2 - I1^2*cos(x3)^2)) * (-c*I1*cos(x3) * x2 + (M+I0) * I1 * g * sin(x3) - b * (M+I0) * x4 - I1^2 * sin(x3)*cos(x3)*x4^2 + (kt/r)*I1*cos(x3)*i_mot + (- alpha0*I1*cos(x3) + alpha1 * (M+I0) * cos(x3)) * d);
        i_dot = -(ke / (L_mot * r)) * x2 - (R_mot / L_mot) * i_mot + (1 / L_mot) * u;
    
        xdot_stato = [xdot1; xdot2; xdot3; xdot4; i_dot];

    else

        if ismember('Frictionless', varargin)
            [A, B_u, ~, C, ~] = lin(IPend, 'Frictionless');
            c = 0;
            b = 0;
        else
            [A, B_u, ~, C, ~] = lin(IPend);
            c  = IPend.c;
            b  = IPend.b;
        end

        n=4;                           % Ordine del sistema senza dinamica del motore
        x_stato = x(1:n);
        x_stimato = x(n+1 : 2*n);
    
        x2 = x_stato(2);
        x3 = x_stato(3);
        x4 = x_stato(4);
        u = -K*x_stimato;        
        i_mot = u;                      % Ingresso (corrente, nessuna dinamica del motore)
    
        % Equazioni in forma di stato senza dinamica elettrica
        xdot1 = x2;
        xdot2 = (1/((M+I0)*I2 - I1^2*cos(x3)^2)) * (-c*I2*x2 + I1^2*g*sin(x3)*cos(x3)-b*I1*cos(x3)*x4 - I1*I2*sin(x3)* x4^2 + (kt/r)*I2*i_mot + (- alpha0*I2 + alpha1*I1*cos(x3)^2)*d);
        xdot3 = x4;
        xdot4 = (1/((M+I0)*I2 - I1^2*cos(x3)^2)) * (-c*I1*cos(x3) * x2 + (M+I0) * I1 * g * sin(x3) - b * (M+I0) * x4 - I1^2 * sin(x3)*cos(x3)*x4^2 + (kt/r)*I1*cos(x3)*i_mot + (- alpha0*I1*cos(x3) + alpha1 * (M+I0) * cos(x3)) * d);
    
        xdot_stato = [xdot1; xdot2; xdot3; xdot4];
    end

    if ismember('NoObs', varargin)
         xdot_stim = xdot_stato;          % Lettura diretta dello stato intero

    else
         y_mis = C*x_stato;
         xdot_stim = A * x_stimato + B_u * u + L * (y_mis - C * x_stimato);
    end

    xdot_ext = [xdot_stato; xdot_stim];
end

function xdot = IPend_f_lin(t, x, input_fun, disturbance_fun, IPend, varargin)

    % xdot = IPend_f_lin(t, x, input_fun, disturbance_fun, IPend, varargin)
    % Funzione di stato del sistema pendolo inverso linearizzato attorno 
    % all'equilibrio instabile; restituisce la derivata del vettore di stato 
    % del sistema
    %
    % INPUT
    % t                 istante di tempo
    % x                 vettore di stato all'istante t
    % input_fun         funzione di ingresso desiderato  @(t, x)
    % disturbance_fun   funzione di ingresso di disturbo @(t, x)
    % IPend             struct dei parametri del sistema
    % varargin          
    %   'Frictionless'  seleziona il sistema frictionless 

    % OUTPUT
    % xdot              derivata del vettore di stato all'istante t


    if ismember('Frictionless', varargin)
        [A, B_u, B_d] = lin(IPend, 'Frictionless');
    else
        [A, B_u, B_d] = lin(IPend);
    end

    u = input_fun(t,x);
    d = disturbance_fun(t, x);
    
    % Calcolo di xdot con le matrici del sistema linearizzato
    xdot = A * x + B_u * u + B_d * d;

end

function d = IPend_no_disturbance(t)

    % d = IPend_no_disturbance(t)
    % Funzione di disturbo nullo
    %
    % INPUT
    % t            istante di tempo
    %
    % OUTPUT
    % d            function handle del disturbo all'istante t

    d = 0*t;

end

function d = IPend_step_disturbance(t, T0, A)

    % d = IPend_step_disturbance(t, T0, A)
    % Funzione di disturbo a scalino di ampiezza A e istante di inizio T0
    %
    % INPUT
    % t            istante di tempo
    % T0           istante di inizio dello scalino
    % A            ampiezza dello scalino
    %
    % OUTPUT
    % d            function handle del disturbo all'istante t
    
    if t>=T0
        d = A + 0*t;
    else
        d = 0*t;
    end
end

function d = IPend_rect_disturbance(t, tspan, A)
    
    % d = IPend_rect_disturbance(t, tspan, A)
    % Funzione di disturbo con andamento rettangolare
    %
    % INPUT
    % t            istante di tempo
    % tspan        intervallo di durata del disturbo (vettore 1x2)
    % A            ampiezza del disturbo
    %
    % OUTPUT
    % d            function handle del disturbo all'istante t

    if t < tspan(1)
        d = 0;
    elseif t>=tspan(1) && t <= tspan(2)
        d = A;
    elseif t > tspan(2)
        d = 0;
    end

end

function u = IPend_no_input(t)

    % u = IPend_no_input(t)
    % Funzione di ingresso nullo
    %
    % INPUT
    % t            istante di tempo
    %
    % OUTPUT
    % u            function handle dell'ingresso all'istante t

    u = 0*t;

end

function u = IPend_PD_input(x,PD)

    % u = IPend_PD_input(x,PD)
    % Restituisce un valore di input generato con un controllo di tipo PD
    %
    % INPUT
    % x         vettore degli stati corrente
    % PD        struct dei parametri del PD (kp, kd)
    %
    % OUTPUT
    % u         function handle dell'ingresso generato (tipo PD)
    
    kp = PD.kp;
    kd = PD.kd;
    
    x3 = x(3);
    x4 = x(4);
    
    u = - kp * x3 - kd * x4;

end

function u = IPend_PID_input(x,PID)

    % u = IPend_PID_input(x,PID)
    % Restituisce un valore di input generato con un controllo di tipo PID
    %
    % INPUT
    % x         vettore degli stati corrente
    % PID       struct dei parametri del PID (kp, kd, ki)
    % 
    % OUTPUT
    % u         function handle dell'ingresso generato (tipo PID)


    
    kp = PID.kp;
    kd = PID.kd;
    ki = PID.ki;

    x3 = x(3);
    x4 = x(4);
    x5 = x(5);

    u = - kp * x3 - kd * x4 - ki * x5;

end

function [t,x] = ode_Euler_b(fun,tspan,x_t0,h)

    % [t,x] = ode_Euler_b(fun,tspan,x_t0,h)
    % Integra una ODE con il metodo di Eulero all'Indietro
    %
    % INPUT
    % fun       funzione dell'ODE
    % tspan     intervallo di intergazione
    % x_t0      condizioni iniziali
    % h         passo di integrazione

    t0 = tspan(1);
    tf = tspan(2);
    t = t0 : h :tf;
    N_h = (tf -t0) / h;
    x(:,1) = x_t0;                                     % Condizione iniziale
    options = optimoptions('fsolve','Display','none'); % Opzioni di fsolve
    
    % Risoluzione con EI usando fsolve ad ogni passo
    for n = 1 : N_h 
        x(:,n+1) = fsolve(@(X) X - x(:,n) - h*feval(fun,t(n+1),X),x(:,n),options);
    end
end

function [t,x] = ode_Euler_f(fun,tspan,x_t0,h)

    % [t,x] = ode_Euler_f(fun,tspan,x_t0,h)
    % Integra una ODE con il metodo di Eulero in Avanti
    %
    % INPUT
    % fun       funzione dell'ODE
    % tspan     intervallo di intergazione
    % x_t0      condizioni iniziali
    % h         passo di integrazione

    t0 = tspan(1);
    tf = tspan(2);
    t = t0 : h : tf;
    N_h = length(t) - 1;
        
    x = zeros(length(x_t0), N_h + 1); % Prealloco memoria
    x(:,1) = x_t0;                    % Condizione iniziale
        
    % Risoluzione con EA
    for n = 1 : N_h
        x(:,n+1) = x(:,n) + h*feval(fun,t(n),x(:,n));
    end
end

function [G_theta_i, G_x_i, G_theta_d, G_x_d] = IPend_FdT(IPend)

    % [G_theta_i, G_x_i, G_theta_d, G_x_d] = IPend_FdT(IPend)
    % Restituisce le funzioni di trasferimento del sistema linearizzato
    % frictionless

    % INPUT
    % IPend         struct dei parametri del sistema

    % OUTPUT
    % G_theta_i     FdT da i a theta
    % G_x_i         FdT da i a x
    % G_theta_d     FdT da d a theta
    % G_x_d         FdT da d a x
    
    % Ricavo i parametri da IPend
    g   = IPend.g;
    kt  = IPend.kt;
    r   = IPend.r;
    I1  = IPend.I1;
    I2  = IPend.I2;
    Mt  = IPend.Mt;
    alpha0 = IPend.alpha0;
    alpha1 = IPend.alpha1;
        
    s = tf('s');                               % Definizione della variabile di Laplace
    Jeq = sqrt(Mt*I2 - I1^2);                  % Termine inerziale equivalente
    den_base = s^2 - (Mt * I1 * g) / Jeq^2;    % Termine comune a denominatore
        
    % FdT in forma di Evans
    % --- G_theta_i ---
    K_theta_i = (kt * I1) / (r * Jeq^2);
    G_theta_i = K_theta_i / den_base;
        
    % --- G_x_i ---
    K_x_i = (kt * I2) / (r * Jeq^2);
    z_xi_quadro = (I1 * g) / I2;
    G_x_i = K_x_i * (s^2 - z_xi_quadro) / (s^2 * den_base);
        
    % --- G_theta_d ---
    K_theta_d = (- alpha0 * I1 + alpha1 * Mt) / Jeq^2;
    G_theta_d = K_theta_d / den_base;
        
    % --- G_x_d ---
    K_x_d = (- alpha0 * I2 + alpha1 * I1) / Jeq^2;
    z_xd_quadro = (- alpha0 * I1 * g) / (- alpha0 * I2 + alpha1 * I1);
    G_x_d = K_x_d * (s^2 - z_xd_quadro) / (s^2 * den_base);

end

function IPend = IPend_parameters()

    % IPend = IPend_parameters()
    % Genera una struct contenente i parametri noti del sistema
    % 
    % La struct di output ha le seguenti chiavi:
    %   M         massa del carrello
    %   I0        massa del pendolo     
    %   I1        momento primo di inerzia del pendolo
    %   I2        momento secondo di inerzia del pendolo
    %   alpha0    integrale di d0 lungo il pendolo
    %   alpha1    integrale di s*d0 lungo il pendolo
    %   b         coefficiente di attrito viscoso sul carrello
    %   c         coefficiente di attrito viscoso sul pendolo
    %   r         raggio delle ruote del carrello
    %   kt        costante di coppia del motore
    %   g         accelerazione di gravità
    %   R_mot     resistenza interna del motore del carrello
    %   L_mot     induttanza interna del motore del carrello


    M = 0.57;
    rho = 0.36;
    l = 0.64;
    g = 9.81;
    c = 0.1;
    b = 0.005;
    r = 0.02;
    kt = 0.05;
    d0 = 0.3;
    R_mot = 2;
    L_mot = 0.5;
    I0 = rho*l;
    I1 = rho*(l^2)/2;
    I2 = rho*(l^3)/3;
    alpha0 = d0*l;
    alpha1 = d0*(l^2)/2;
    
    % Assegnazione dei parametri della struct IPend
    IPend.M = M;
    IPend.g = g;
    IPend.c = c;
    IPend.b = b;
    IPend.r = r;
    IPend.kt = kt;
    IPend.I0 = I0;
    IPend.I1 = I1;
    IPend.I2 = I2;
    IPend.alpha0 = alpha0;
    IPend.alpha1 = alpha1;
    IPend.Mt = M+ I0;
    IPend.R_mot = R_mot;
    IPend.L_mot = L_mot;
    IPend.ke = kt;
end

function Reg = Reg_parameters(omegan, xi, IPend, ki)

    
    % Reg = Reg_parameters(omegan, xi, IPend, ki)
    % Funzione del regolatore di tipo PD o PID. 
    % 
    % Restituisce le costanti kp e kd del PD necessarie ad avere i due poli in 
    % anello chiuso con pulsazione naturale e smorzamento specificati. 
    %
    % Se specificato, restituisce anche la costante ki calcolata da kp e kd per
    % garantire l'asintotica stabilità di un PID costruito con le medesime
    % kp e kd

    % INPUT
    % omegan    pulsazione naturale desiderata
    % xi        smorzamento desiderato dei poli
    % IPend     struct con i parametri del sistema
    % flag      flag per selezionare PID o PD

    % OUTPUT
    % Reg       struct con i coefficienti del regolatore (PD o PID)
    
    % Ricavo i parametri IPend
    M  = IPend.M;
    g  = IPend.g;
    kt = IPend.kt;
    r  = IPend.r;
    I0 = IPend.I0;
    I1 = IPend.I1;
    I2 = IPend.I2;
    Jeq= sqrt((M+I0)*I2 -I1^2);
    Mt = M +I0;
    
    % Assegnazione di kp e kd
    Reg.kd = (2*xi*omegan*r*Jeq^2)/(kt*I1);
    Reg.kp = ( omegan^2+((Mt*I1*g)/Jeq^2) )*((r*Jeq^2)/(kt*I1));
                                                   
    if nargin == 4
        Reg.ki = ki;         % Controllore PID con il ki specificato   
    else
        Reg.ki=0;            % Controllore PD se non specificato ki
    end
end

function [A, B_u, B_d, C, D] = lin(IPend, varargin)
            
    % [A, B_u, B_d, C, D] = lin(IPend, varargin)
    % Restituisce le matrici del sistema linearizzato attorno a theta=0

    % INPUT
    % IPend     struct dei parametri del sistema
    % flag      
    %   'Frictionless'      seleziona il sistema frictionless
    %   'Motor'             seleziona il sistema con la dinamica del motore

    
    if ismember('Frictionless', varargin)
        c=0;
        b=0;
    else
        c  = IPend.c;
        b  = IPend.b;
    end
    
    % Ricavo i parametri IPend
    g  = IPend.g;
    I1 = IPend.I1;
    M  = IPend.M;
    I2 = IPend.I2;
    I0 = IPend.I0;
    kt = IPend.kt;
    r  = IPend.r;
    alpha0 = IPend.alpha0;
    alpha1 = IPend.alpha1;
    R_mot = IPend.R_mot;
    L_mot = IPend.L_mot;
    ke = kt;
    
    % Definisco Jeq2
    Jeq = sqrt( (M+I0)*I2 - I1^2 );

    if ~ismember('Motor', varargin)
        
        % Matrice A
        A = [ 0, 1,                   0,                   0;
              0, -c*I2/Jeq^2,         I1^2*g/Jeq^2,        -b*I1/Jeq^2;
              0, 0,                   0,                   1;
              0, -c*I1/Jeq^2,         (M+I0)*I1*g/Jeq^2,   -b*(M+I0)/Jeq^2];
        
        % Vettore b_u
        B_u = [ 0;
               (kt/r)*I2 / Jeq^2;
                0;
               (kt/r)*I1 / Jeq^2];
        
        % Vettore b_d
        B_d = [ 0;
               (- alpha0*I2 + alpha1*I1) / Jeq^2;
                0;
               (- alpha0*I1 + alpha1*(M+I0)) / Jeq^2];
        
        % Vettore dell'uscita 
        C = [1 0 0 0;
             0 0 1 0];
        
        % Matrice D
        D = [0;0];

    else
        % Matrice A
        A = [ 0, 1,                   0,                   0,                  0;
                  0, -c*I2/Jeq^2,         I1^2*g/Jeq^2,        -b*I1/Jeq^2,          (kt*I2)/(r*Jeq^2);
                  0, 0,                   0,                   1,                  0;
                  0, -c*I1/Jeq^2,         (M+I0)*I1*g/Jeq^2,   -b*(M+I0)/Jeq^2,      (kt*I1)/(r*Jeq^2);
                  0, -ke/(L_mot*r),           0,                   0,                 -R_mot/L_mot];
        
        % Vettore b_u
        B_u = [ 0;
                    0;
                    0;
                    0;
                    1/L_mot];
        
        % Vettore b_d
        B_d = [ 0;
                   (- alpha0*I2 + alpha1*I1) / Jeq^2;
                    0;
                   (- alpha0*I1 + alpha1*(M+I0)) / Jeq^2;
                    0];
        
        % Vettore dell'uscita 
        C = [1 0 0 0 0;
             0 0 1 0 0];
        
        % Matrice D
        D = [0;0];
    end
end