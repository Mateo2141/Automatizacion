


function elevator_sim()
    DT = 1;
    speed = 1/5;           
    floors = 3;
    door_open_time = 20;  
    door_trans = 2;        

    scenarios = define_scenarios();
    nsc = numel(scenarios);

    fig = figure('Units','normalized','Position',[0.03 0.03 0.94 0.9],'Name','Escenarios Ascensor (EMG/RESET)');

    for si = 1:nsc
        sc = scenarios{si};
        fprintf('\n===== Escenario %d: %s =====\n', si, sc.name);

        [t, floor_log, pos_log, door_log, any_outside, any_inside, pass_log, block_log, emg_log, event_log] = ...
            run_simulation(sc.events, sc.Tsim, DT, speed, floors, door_open_time, door_trans);

        print_event_log(event_log);

        subplot(nsc,4,(si-1)*4 + 1);
        stairs(t, floor_log,'LineWidth',1.5); ylim([0.5 floors+0.5]); grid on;
        ylabel('Piso'); if si==1, title('Piso (entero)'); end
        text(0.02,0.9,sc.name,'Units','normalized','FontSize',9,'BackgroundColor','w');

        subplot(nsc,4,(si-1)*4 + 2);
        plot(t, pos_log,'LineWidth',1.2); hold on;
        ylabel('Pos cont'); if si==1, title('Posición de manera continua'); end
        grid on; ylim([0.9 floors + 0.1]);

        subplot(nsc,4,(si-1)*4 + 3);
        stairs(t, door_log,'LineWidth',1.2); hold on;
        stairs(t, any_outside*0.6,'LineWidth',1.0); stairs(t, any_inside*0.4,'LineWidth',1.0);
        ylim([-0.5 3.5]); grid on;
        if si==1, title('Puertas (estado) y llamadas (outside/inside)'); end
        if si==1
            legend({'Door','Outside(any)','Inside(any)'}, 'Location','northwest');
        end

        subplot(nsc,4,(si-1)*4 + 4);
        hold on;
        stairs(t, double(pass_log), 'LineWidth',1.5); % Sp
        stairs(t, double(block_log)*0.6, 'LineWidth',1.2); % Sd scaled
        stairs(t, double(emg_log)*0.9, 'LineWidth',1.2);   % B1 scaled
        ylim([-0.1 1.1]);
        xlabel('Tiempo (s)');
        if si==1, title('Sensores: Sp (peso) / Sd (bloq) / B1 (emg)'); end
        grid on;
        if si==1
            legend({'Sp (peso)','Sd (bloq)','B1 (emg)'}, 'Location','northwest');
        end
    end


    % ----------------------- funciones -----------------------
    function scen = define_scenarios()
        e1 = [ struct('time',2,'type','call','arg',1), struct('time',4,'type','enter','arg',true), struct('time',5,'type','press','arg',3) ];
        e2 = [ struct('time',2,'type','call','arg',1), struct('time',4,'type','enter','arg',true), struct('time',5,'type','press','arg',3), struct('time',10,'type','exit','arg',false) ];
        e3 = [ struct('time',5,'type','call','arg',3) ];
        e4 = [ struct('time',2,'type','call','arg',1), struct('time',4,'type','enter','arg',true), struct('time',5,'type','press','arg',3), struct('time',24,'type','block','arg',true), struct('time',40,'type','block','arg',false) ];
        e5 = [ struct('time',2,'type','call','arg',1), struct('time',4,'type','enter','arg',true), struct('time',5,'type','press','arg',3), struct('time',22,'type','emg','arg',true), struct('time',40,'type','reset','arg',true) ];
        e6 = [ struct('time',2,'type','call','arg',2), struct('time',6,'type','call','arg',3), struct('time',8,'type','call','arg',1), struct('time',15,'type','enter','arg',true), struct('time',16,'type','press','arg',2) ];

        scen = {
            struct('name','Viaje normal','events',e1,'Tsim',80), ...
            struct('name','Pasajero sale antes de mover','events',e2,'Tsim',80), ...
            struct('name','Llamada externa con cabina vacía','events',e3,'Tsim',80), ...
            struct('name','Bloqueo de puertas impide movimiento','events',e4,'Tsim',100), ...
            struct('name','Paro de emergencia','events',e5,'Tsim',120), ...
            struct('name','Múltiples llamadas','events',e6,'Tsim',100) ...
        };
    end

    function [t, floor_log, pos_log, door_log, any_outside, any_inside, pass_log, block_log, emg_log, event_log] = ...
            run_simulation(events, Tsim, DT, speed, floors, door_open_time, door_trans)

        % Estado local
        time = 0;
        pos = 1.0;
        motor = 0;
        direction = 0;
        door_state = 0; door_timer = 0; door_counter = 0;
        door_block = false;
        passenger = false;
        emergency = false;
        inside = false(1,floors);
        outside = false(1,floors);

        % Logs
        t = 0;
        pos_log = pos;
        floor_log = round(pos);
        door_log = door_state;
        any_outside = double(any(outside));
        any_inside = double(any(inside));
        pass_log = double(passenger);
        block_log = double(door_block);
        emg_log = double(emergency);
        event_log = {};
        next_event = 1;
        Nstep = max(1, round(Tsim/DT));

        for k = 1:Nstep
            while next_event <= length(events) && events(next_event).time <= time
                e = events(next_event);
                switch e.type
                    case 'call'
                        outside(e.arg) = true;
                        event_log{end+1} = sprintf('[t=%d] Call outside piso %d',time,e.arg);
                    case 'enter'
                        passenger = logical(e.arg);
                        event_log{end+1} = sprintf('[t=%d] Enter sensor (Sp) -> %d',time,passenger);
                    case 'exit'
                        passenger = logical(e.arg);
                        if ~passenger
                            inside(:)=false;
                            event_log{end+1} = sprintf('[t=%d] Exit (Sp=0) -> internal cleared',time);
                        else
                            event_log{end+1} = sprintf('[t=%d] Enter (Sp=1) event',time);
                        end
                    case 'press'
                        if ~emergency
                            if passenger
                                inside(e.arg)=true;
                                event_log{end+1} = sprintf('[t=%d] Press internal P%d',time,e.arg);
                            else
                                event_log{end+1} = sprintf('[t=%d] Ignored press P%d (no passenger)',time,e.arg);
                            end
                        else
                            event_log{end+1} = sprintf('[t=%d] Press internal P%d IGNORED during EMERGENCY',time,e.arg);
                        end
                    case 'block'
                        if ~emergency
                            door_block = logical(e.arg);
                            event_log{end+1} = sprintf('[t=%d] Door block (Sd) = %d',time,door_block);
                        else
                            event_log{end+1} = sprintf('[t=%d] Door block command IGNORED during EMERGENCY',time);
                        end
                    case 'emg'
                        emergency = true;
                        event_log{end+1} = sprintf('[t=%d] EMG (B1) ACTIVATED - system stopped',time);
                    case 'reset'
                        if emergency
                            emergency = false;
                            event_log{end+1} = sprintf('[t=%d] RESET (B2) -> EMERGENCY CLEARED',time);
                        else
                            event_log{end+1} = sprintf('[t=%d] RESET (B2) received but system not in emergency',time);
                        end
                    otherwise
                        event_log{end+1} = sprintf('[t=%d] Evento desconocido: %s', time, e.type);
                end
                next_event = next_event + 1;
            end

            if emergency
                motor = 0;
                direction = 0;
            else
                % puertas (solo si no hay emergencia)
                switch door_state
                    case 0 % cerrado
                        door_timer = 0;
                        if abs(pos - round(pos)) < 1e-6
                            cf = round(pos);
                            if outside(cf) || inside(cf)
                                door_state = 1; door_counter = 0;
                            end
                        end
                    case 1 % abriendo
                        door_counter = door_counter + DT;
                        if door_counter >= door_trans
                            door_state = 2; door_counter = 0; door_timer = 0;
                            cf = round(pos);
                            if cf>=1 && cf<=floors
                                outside(cf)=false; inside(cf)=false;
                                event_log{end+1}=sprintf('[t=%d] Puertas abiertas piso %d (call atendida)',time,cf);
                            end
                        end
                    case 2 % abiertas
                        if door_block, door_timer = 0; else door_timer = door_timer + DT; end
                        cf = round(pos); cf = max(1,min(floors,cf));
                        local_instr = inside(cf) || outside(cf);
                        if door_timer >= door_open_time && ~door_block && ~local_instr
                            door_state = 3; door_counter = 0;
                            event_log{end+1}=sprintf('[t=%d] Puertas iniciando cierre (timeout) piso %d',time,cf);
                        end
                    case 3 % cerrando
                        door_counter = door_counter + DT;
                        if door_counter >= door_trans
                            door_state = 0; door_counter = 0; event_log{end+1}=sprintf('[t=%d] Puertas cerradas',time);
                        end
                end

                if door_state==0 && ~door_block
                    if ~passenger, inside(:)=false; end
                    [target, direction] = pick_target_scan_local(inside, outside, round(pos), direction, floors);
                    if target==0, motor=0; else motor = sign(target - round(pos)); end
                else
                    motor = 0;
                end
            end

            if ~emergency && motor ~= 0 && door_state==0 && ~door_block
                pos = pos + motor * speed * DT;
            end
            pos = max(1, min(floors, pos));

            af = round(pos);
            if ~emergency && abs(pos - af) < 1e-3
                if (outside(af) || inside(af)) && door_state==0
                    door_state = 1; door_counter = 0; motor=0;
                    event_log{end+1} = sprintf('[t=%d] Llegada piso %d -> abrir',time,af);
                end
            end

            t(end+1,1) = time;
            pos_log(end+1,1) = pos;
            floor_log(end+1,1) = round(pos);
            door_log(end+1,1) = door_state;
            any_outside(end+1,1) = double(any(outside));
            any_inside(end+1,1) = double(any(inside));
            pass_log(end+1,1) = double(passenger);
            block_log(end+1,1) = double(door_block);
            emg_log(end+1,1) = double(emergency);

            % avanzar 
            time = time + DT;
        end

        t = t(2:end); pos_log = pos_log(2:end); floor_log = floor_log(2:end);
        door_log = door_log(2:end); any_outside = any_outside(2:end); any_inside = any_inside(2:end);
        pass_log = pass_log(2:end); block_log = block_log(2:end); emg_log = emg_log(2:end);

        if isempty(event_log)
            event_log = {'(sin eventos)'};
        end
    end

    function [target, new_dir] = pick_target_scan_local(inside, outside, cur_floor, dir, floors)
        targets = inside | outside;
        if ~any(targets)
            target = 0; new_dir = 0; return;
        end
        idx = 1:floors;
        if dir == 0
            dists = inf(1,floors);
            for ii=1:floors
                if targets(ii), dists(ii)=abs(ii-cur_floor); end
            end
            [~, target] = min(dists); new_dir = sign(target - cur_floor);
            if target==cur_floor, new_dir=0; end
        elseif dir == 1
            ups = find(targets & (idx > cur_floor));
            if ~isempty(ups), target = min(ups); new_dir = 1;
            else
                downs = find(targets & (idx < cur_floor));
                if ~isempty(downs), target = max(downs); new_dir = -1; else target=0; new_dir=0; end
            end
        else % dir == -1
            downs = find(targets & (idx < cur_floor));
            if ~isempty(downs), target = max(downs); new_dir = -1;
            else
                ups = find(targets & (idx > cur_floor));
                if ~isempty(ups), target = min(ups); new_dir = 1; else target=0; new_dir=0; end
            end
        end
    end

    function print_event_log(event_log)
        fprintf('--- Eventos (orden cronológico) ---\n');
        if isempty(event_log)
            fprintf('  (sin eventos)\n');
            return;
        end
        for i=1:numel(event_log)
            fprintf('  %s\n', event_log{i});
        end
        fprintf('---------------------------------------------\n\n');
    end

end
