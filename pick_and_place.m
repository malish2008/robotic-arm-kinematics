% 3-DOF ARM: kinematics, safe pick-and-place path and plots
clear; clc; close all;
L = [0.30 0.40 0.30];                       % link lengths in metres

% Waypoints [x y z] in metres
W = [0.35 0.00 0.55     % 1 home
     0.50 0.00 0.55     % 2 above pick
     0.50 0.00 0.40     % 3 pick (gripper closes)
     0.50 0.00 0.55     % 4 lift
     0.30 0.40 0.55     % 5 above drop A
     0.30 0.40 0.35     % 6 drop A (gripper opens)
     0.30 0.40 0.55     % 7 retreat
     0.35 0.00 0.55 ];  % 8 home
grip = [0 0 1 1 1 0 0 0];                   % gripper state after each waypoint (1 = closed)

% Inverse kinematics for every waypoint
Q = zeros(size(W,1), 3);
for i = 1:size(W,1)
    Q(i,:) = ik(W(i,:), L);
    if any(isnan(Q(i,:))), error('Waypoint %d is out of reach', i); end
end

% Smooth (quintic) motion between waypoints
T = 1.5;  dt = 0.02;  t_seg = 0:dt:T;  tau = t_seg / T;
s  = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
ds = (30*tau.^2 - 60*tau.^3 + 30*tau.^4) / T;
q = []; qd = []; t = []; g = [];
for k = 1:size(Q,1)-1
    dq = Q(k+1,:) - Q(k,:);
    q  = [q;  Q(k,:) + s' * dq];
    qd = [qd; ds' * dq];
    t  = [t;  (k-1)*T + t_seg'];
    g  = [g;  grip(k) * ones(numel(s),1)];
end

% Hand and elbow positions along the path
n = size(q,1);  P = zeros(n,3);  E = zeros(n,3);
for i = 1:n
    pts = armpoints(q(i,:), L);
    E(i,:) = pts(3,:);
    P(i,:) = pts(4,:);
end

% ---------- SAFETY CHECKS ----------
lim_lo = deg2rad([-170 -10 -150]);
lim_hi = deg2rad([ 170 100  -10]);
qmin = min(q);  qmax = max(q);
ok_limits  = all(qmin >= lim_lo) && all(qmax <= lim_hi);
min_clear  = min([E(:,3); P(:,3)]);
min_sinq3  = min(abs(sin(q(:,3))));
peak_speed = max(abs(rad2deg(qd(:))));
min_reach  = min(hypot(P(:,1), P(:,2)));

pf = {'FAIL','PASS'};
fprintf('\n--- SAFETY REPORT ---\n');
fprintf('Joint limits   : %s  (q1 %.1f..%.1f, q2 %.1f..%.1f, q3 %.1f..%.1f deg)\n', ...
    pf{ok_limits+1}, rad2deg(qmin(1)), rad2deg(qmax(1)), rad2deg(qmin(2)), ...
    rad2deg(qmax(2)), rad2deg(qmin(3)), rad2deg(qmax(3)));
fprintf('Floor clearance: %s  (lowest point %.3f m, need >= 0.05)\n', ...
    pf{(min_clear >= 0.05)+1}, min_clear);
fprintf('Singularity    : %s  (min |sin q3| = %.2f, need >= %.2f)\n', ...
    pf{(min_sinq3 >= sin(deg2rad(10)))+1}, min_sinq3, sin(deg2rad(10)));
fprintf('Base axis      : %s  (closest to the base axis %.2f m, need >= 0.05)\n', ...
    pf{(min_reach >= 0.05)+1}, min_reach);
fprintf('Peak speed     : %s  (%.1f deg/s, limit 120)\n', ...
    pf{(peak_speed <= 120)+1}, peak_speed);
fprintf('Total time     : %.1f s\n\n', t(end));

% ---------- PLOT 1: joint trajectories ----------
f1 = figure('Name','Trajectory','Position',[100 100 900 700]);
subplot(3,1,1); plot(t, rad2deg(q), 'LineWidth', 1.3); grid on;
ylabel('Angle (deg)'); legend('q1 base','q2 shoulder','q3 elbow');
title('Joint trajectories and gripper state');
subplot(3,1,2); plot(t, rad2deg(qd), 'LineWidth', 1.3); grid on;
ylabel('Speed (deg/s)');
subplot(3,1,3); stairs(t, g, 'LineWidth', 1.5); grid on;
ylim([-0.2 1.2]); yticks([0 1]); yticklabels({'Open','Closed'});
ylabel('Gripper'); xlabel('Time (s)');
exportgraphics(f1, 'joint_trajectories.png', 'Resolution', 200);

% ---------- PLOT 2: 3D path ----------
f2 = figure('Name','Path','Position',[100 100 800 700]);
hold on; grid on; axis equal;
xlim([-0.2 0.7]); ylim([-0.2 0.7]); zlim([0 0.9]); view(45, 25);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
plot3(P(:,1), P(:,2), P(:,3), 'b-', 'LineWidth', 1.5);
plot3(W(:,1), W(:,2), W(:,3), 'ks', 'MarkerSize', 8);
for k = [1 3 6]
    pp = armpoints(Q(k,:), L);
    plot3(pp(:,1), pp(:,2), pp(:,3), '-o', 'LineWidth', 2.5);
end
title('Pick-and-place path (home, pick, drop A poses)');
legend('Hand path','Waypoints','Home pose','Pick pose','Drop pose','Location','northeast');
exportgraphics(f2, 'pick_and_place_path.png', 'Resolution', 200);

% ---------- ANIMATION (shown last) ----------
disp('Animation starts in 5 seconds. Start your screen recording now.');
pause(5);
f3 = figure('Name','Animation','Position',[100 100 800 700]);
hold on; grid on; axis equal;
xlim([-0.2 0.7]); ylim([-0.2 0.7]); zlim([0 0.9]); view(45, 25);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
plot3(P(:,1), P(:,2), P(:,3), '-', 'Color', [0.7 0.7 0.7]);
plot3(W(:,1), W(:,2), W(:,3), 'ks', 'MarkerSize', 8);
armLine = plot3(0,0,0, '-o', 'LineWidth', 3, 'MarkerSize', 7);
handDot = plot3(0,0,0, 'p', 'MarkerSize', 14, 'MarkerEdgeColor', 'k');
for i = 1:2:n
    pp = armpoints(q(i,:), L);
    set(armLine, 'XData', pp(:,1), 'YData', pp(:,2), 'ZData', pp(:,3));
    if g(i) == 1
        col = 'g'; msg = 'Gripper CLOSED (holding)';
    else
        col = 'r'; msg = 'Gripper OPEN';
    end
    set(handDot, 'XData', pp(end,1), 'YData', pp(end,2), 'ZData', pp(end,3), ...
                 'MarkerFaceColor', col);
    title(msg);
    drawnow;
    pause(0.02);
end
disp('Done. Saved: joint_trajectories.png and pick_and_place_path.png');

% ================= FUNCTIONS (keep at the end of the file) =================
function q = ik(p, L)
    x = p(1); y = p(2); z = p(3);
    q1 = atan2(y, x);
    r  = hypot(x, y);
    s  = z - L(1);
    D  = (r^2 + s^2 - L(2)^2 - L(3)^2) / (2*L(2)*L(3));
    if abs(D) > 1
        q = [NaN NaN NaN];
        return
    end
    q3 = atan2(-sqrt(1 - D^2), D);
    q2 = atan2(s, r) - atan2(L(3)*sin(q3), L(2) + L(3)*cos(q3));
    q  = [q1 q2 q3];
end

function pts = armpoints(q, L)
    r1 = L(2)*cos(q(2));
    z1 = L(1) + L(2)*sin(q(2));
    r2 = r1 + L(3)*cos(q(2) + q(3));
    z2 = z1 + L(3)*sin(q(2) + q(3));
    pts = [0 0 0;
           0 0 L(1);
           r1*cos(q(1)) r1*sin(q(1)) z1;
           r2*cos(q(1)) r2*sin(q(1)) z2];
end
