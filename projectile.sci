// Projectile Motion Simulator with Air Resistance
// Author: Academic Project
// Scilab 2026+ Compatible

clear; clc; clf;

// --- Constants & Parameters ---
g = 9.81;           // Gravity (m/s^2)
m = 1.0;            // Mass (kg)
k = 0.1;            // Drag coefficient (simplified constant)
dt = 0.01;          // Time step (s)
angles = [30, 45, 60]; // Launch angles (degrees)
v0 = 50;            // Initial Velocity (m/s)

// --- Functions ---

// 1. Ideal Case Calculation
function [x, y] = ideal_traj(v0, theta, dt)
    theta_rad = theta * %pi / 180;
    vx = v0 * cos(theta_rad);
    vy = v0 * sin(theta_rad);
    t = 0;
    x = 0; y = 0;
    while y >= 0
        t = t + dt;
        x = [x, vx * t];
        y = [y, (vy * t) - (0.5 * g * t^2)];
    end
endfunction

// 2. Drag Case Calculation (Euler Method)
function [x, y] = drag_traj(v0, theta, m, k, dt)
    theta_rad = theta * %pi / 180;
    vx = v0 * cos(theta_rad);
    vy = v0 * sin(theta_rad);
    x = 0; y = 0;
    curr_x = 0; curr_y = 0;
    
    while curr_y >= 0
        v = sqrt(vx^2 + vy^2);
        ax = -(k/m) * v * vx;
        ay = -g - (k/m) * v * vy;
        
        vx = vx + ax * dt;
        vy = vy + ay * dt;
        curr_x = curr_x + vx * dt;
        curr_y = curr_y + vy * dt;
        
        if curr_y >= 0 then
            x = [x, curr_x];
            y = [y, curr_y];
        end
    end
endfunction

// --- Simulation and Plotting ---

// Setup Graph 1: Trajectories
scf(0);
xtitle("Projectile Trajectory Comparison", "Distance (m)", "Height (m)");
colors = [2, 3, 5]; // Color indices

for i = 1:length(angles)
    // Ideal
    [xi, yi] = ideal_traj(v0, angles(i), dt);
    plot(xi, yi, '--', "color", colors(i));
    
    // Drag
    [xd, yd] = drag_traj(v0, angles(i), m, k, dt);
    plot(xd, yd, '-', "color", colors(i));
    
    // Output stats
    printf("Angle: %d degrees\n", angles(i));
    printf("  Ideal: MaxH=%.2f, Range=%.2f\n", max(yi), xi($));
    printf("  Drag:  MaxH=%.2f, Range=%.2f\n\n", max(yd), xd($));
end
legend(["30 deg Ideal", "30 deg Drag", "45 deg Ideal", "45 deg Drag", "60 deg Ideal", "60 deg Drag"]);
xgrid;

// Setup Graph 2: Range vs Angle
scf(1);
range_ideal = []; range_drag = [];
angle_range = 0:5:90;

for a = angle_range
    [xi, yi] = ideal_traj(v0, a, dt);
    range_ideal = [range_ideal, xi($)];
    
    [xd, yd] = drag_traj(v0, a, m, k, dt);
    range_drag = [range_drag, xd($)];
end

plot(angle_range, range_ideal, '-o', "color", 'blue');
plot(angle_range, range_drag, '-s', "color", 'red');
xtitle("Range vs Launch Angle", "Angle (degrees)", "Range (m)");
legend(["Ideal Case", "With Air Resistance"]);
xgrid;
