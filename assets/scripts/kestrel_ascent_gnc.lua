-- LV-01 Kestrel Onboard Flight Computer GNC Script (LuaJIT 2.1 Sandbox)
-- Strapdown INS + Atmospheric Gravity Turn + Closed-Loop 200 km Circularization
-- Uses ONLY noisy onboard sensors (IMU, Star Tracker, Barometer, Tank Sensors).

local sqrt = math.sqrt
local cos  = math.cos
local sin  = math.sin
local max  = math.max
local pi   = math.pi

local MU_EARTH   = 3.986004418e14
local R_EARTH    = 6378137.0
local R_EARTH_SQ = R_EARTH * R_EARTH
local J2_COEFF   = -1.5 * 1.08262668e-3 * MU_EARTH * R_EARTH_SQ
local OMEGA_E    = 7.2921150e-5
local TARGET_ALT = 200000.0
local R_TARGET   = R_EARTH + TARGET_ALT
local V_CIRC     = sqrt(MU_EARTH / R_TARGET)
local DEG2RAD    = pi / 180.0

-- Strapdown INS state (Earth-centered inertial, pad at +X, East = +Y, North = +Z)
local rx, ry, rz = R_EARTH, 0.0, 0.0
local vx, vy, vz = 0.0, OMEGA_E * R_EARTH, 0.0
local qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0

-- Mission phase state machine
local phase = 0 -- 0=pad/vertical, 1=S1_gravity_turn, 2=sep_coast, 3=S2_ascent, 4=orbit_coast
local lifted_off = false
local s1_ignited = false
local stage_sep_met = 0.0
local fairing_jettisoned = false
local ins_a_thrust = 15.0

-- Cached read-only subtable handles (bound on first tick to avoid repeated proxy hops)
local s_gyro, s_accel, s_st, s_st_q, s_t_s1_lox, s_t_s1_ch4, s_t_s2_lox, s_t_s2_ch4
local c_thr, c_sht, c_g1, c_g2, c_rcs

local function clamp(x, lo, hi)
    if x < lo then return lo end
    if x > hi then return hi end
    return x
end

function init(config)
    rx, ry, rz = R_EARTH, 0.0, 0.0
    vx, vy, vz = 0.0, OMEGA_E * R_EARTH, 0.0
    qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0
    phase = 0
    lifted_off = false
    s1_ignited = false
    stage_sep_met = 0.0
    fairing_jettisoned = false
    ins_a_thrust = 15.0
    s_gyro = nil
end

function step(dt, sensors, cmd)
    if s_gyro == nil then
        local imu = sensors.imu
        s_gyro = imu.gyro_b
        s_accel = imu.accel_b
        s_st = sensors.star_tracker
        s_st_q = s_st.q
        local prop = sensors.propellant
        s_t_s1_lox = prop["s1_tank_lox"]
        s_t_s1_ch4 = prop["s1_tank_lch4"]
        s_t_s2_lox = prop["s2_tank_lox"]
        s_t_s2_ch4 = prop["s2_tank_lch4"]
        c_thr = cmd.throttle
        c_sht = cmd.shutdown
        local gimb = cmd.gimbal
        c_g1 = gimb["s1_eng_cluster"]
        c_g2 = gimb["s2_eng_vac"]
        c_rcs = cmd.rcs_torque_b
    end

    local gx_b, gy_b, gz_b = s_gyro.x, s_gyro.y, s_gyro.z

    -- Phase 4 fast coast path: engines off, damp residual rates with deadband
    if phase == 4 then
        if (gx_b * gx_b + gy_b * gy_b + gz_b * gz_b) > 1e-5 then
            c_rcs.x = clamp(-1.2 * gx_b, -0.5, 0.5)
            c_rcs.y = clamp(-1.2 * gy_b, -0.5, 0.5)
            c_rcs.z = clamp(-1.2 * gz_b, -0.5, 0.5)
        end
        return
    end

    local met = sensors.met
    local ax_b, ay_b, az_b = s_accel.x, s_accel.y, s_accel.z

    -- 1. Propagate strapdown INS attitude & inertial state
    if not lifted_off then
        if ax_b > 11.0 then
            lifted_off = true
        else
            local th = OMEGA_E * dt
            local c, s = cos(th), sin(th)
            local nrx = rx * c - ry * s
            local nry = rx * s + ry * c
            rx, ry = nrx, nry
            vx, vy, vz = -OMEGA_E * ry, OMEGA_E * rx, 0.0
            local hth = 0.5 * th
            local cq, sq = cos(hth), sin(hth)
            local nw = cq * qw - sq * qz
            local nx = cq * qx - sq * qy
            local ny = cq * qy + sq * qx
            local nz = cq * qz + sq * qw
            qw, qx, qy, qz = nw, nx, ny, nz
        end
    end

    if lifted_off then
        local half_dt = 0.5 * dt
        local nw = qw + half_dt * (-qx * gx_b - qy * gy_b - qz * gz_b)
        local nx = qx + half_dt * ( qw * gx_b + qy * gz_b - qz * gy_b)
        local ny = qy + half_dt * ( qw * gy_b - qx * gz_b + qz * gx_b)
        local nz = qz + half_dt * ( qw * gz_b + qx * gy_b - qy * gx_b)
        local inv_qn = 1.0 / sqrt(nw * nw + nx * nx + ny * ny + nz * nz)
        qw, qx, qy, qz = nw * inv_qn, nx * inv_qn, ny * inv_qn, nz * inv_qn

        -- Fuse star tracker attitude once above atmosphere
        if s_st.valid then
            local sw, sx, sy, sz = s_st_q.w, s_st_q.x, s_st_q.y, s_st_q.z
            if (qw * sw + qx * sx + qy * sy + qz * sz) < 0.0 then
                sw, sx, sy, sz = -sw, -sx, -sy, -sz
            end
            qw = 0.90 * qw + 0.10 * sw
            qx = 0.90 * qx + 0.10 * sx
            qy = 0.90 * qy + 0.10 * sy
            qz = 0.90 * qz + 0.10 * sz
            local inv_n2 = 1.0 / sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
            qw, qx, qy, qz = qw * inv_n2, qx * inv_n2, qy * inv_n2, qz * inv_n2
        end

        -- Rotate specific force Body -> Inertial
        local tx = 2.0 * (qy * az_b - qz * ay_b)
        local ty = 2.0 * (qz * ax_b - qx * az_b)
        local tz = 2.0 * (qx * ay_b - qy * ax_b)
        local anx = ax_b + qw * tx + (qy * tz - qz * ty)
        local any = ay_b + qw * ty + (qz * tx - qx * tz)
        local anz = az_b + qw * tz + (qx * ty - qy * tx)

        -- Earth point-mass + J2 gravity
        local r2 = rx * rx + ry * ry + rz * rz
        local r = sqrt(r2)
        local inv_r3 = 1.0 / (r2 * r)
        local inv_r5 = inv_r3 / r2
        local z2_r2 = (rz * rz) / r2
        local j2f = J2_COEFF * inv_r5
        local j2xy = 1.0 - 5.0 * z2_r2
        local atx = -MU_EARTH * rx * inv_r3 + j2f * rx * j2xy + anx
        local aty = -MU_EARTH * ry * inv_r3 + j2f * ry * j2xy + any
        local atz = -MU_EARTH * rz * inv_r3 + j2f * rz * (3.0 - 5.0 * z2_r2) + anz

        local half_dt2 = 0.5 * dt * dt
        rx = rx + vx * dt + atx * half_dt2
        ry = ry + vy * dt + aty * half_dt2
        rz = rz + vz * dt + atz * half_dt2
        vx = vx + atx * dt
        vy = vy + aty * dt
        vz = vz + atz * dt

        if ax_b > 1.0 then
            ins_a_thrust = 0.85 * ins_a_thrust + 0.15 * ax_b
        end
    end

    -- 2. Local vertical (u_r), equatorial East (u_e), and air/orbital velocities
    local r_mag = sqrt(rx * rx + ry * ry + rz * rz)
    local alt = r_mag - R_EARTH
    local inv_r = 1.0 / r_mag
    local urx, ury, urz = rx * inv_r, ry * inv_r, rz * inv_r
    local inv_en = 1.0 / sqrt(urx * urx + ury * ury)
    local uex, uey, uez = -ury * inv_en, urx * inv_en, 0.0

    local vr = vx * urx + vy * ury + vz * urz
    local vh = vx * uex + vy * uey

    local des_x, des_y, des_z = urx, ury, urz
    local active_stage = 0 -- 1=S1, 2=S2, 0=coast

    if phase == 0 then
        if not s1_ignited then
            cmd.fire_stage(0)
            s1_ignited = true
        end
        c_thr["s1_eng_cluster"] = 1.0
        active_stage = 1
        local v_air_x = vx + OMEGA_E * ry
        local v_air_y = vy - OMEGA_E * rx
        local v_air_mag = sqrt(v_air_x * v_air_x + v_air_y * v_air_y + vz * vz)
        if alt > 220.0 and v_air_mag > 38.0 then
            phase = 1
        end

    elseif phase == 1 then
        active_stage = 1
        local v_air_x = vx + OMEGA_E * ry
        local v_air_y = vy - OMEGA_E * rx
        local v_air_sq = v_air_x * v_air_x + v_air_y * v_air_y + vz * vz
        local v_air_mag = sqrt(v_air_sq)

        -- Max-Q throttle bucket
        local est_q = 0.5 * (sensors.baro_pa / 68892.0) * v_air_sq
        local thr = 1.0
        if est_q > 38000.0 then
            thr = 0.72
        elseif est_q > 30000.0 then
            thr = 0.85
        end
        c_thr["s1_eng_cluster"] = thr

        -- Gravity turn: pitchover to 25 deg from vertical, prograde through max-Q,
        -- then gradually flatten to 14 deg above horizontal by S1 MECO (~75-85 km)
        if alt < 3500.0 then
            local frac = clamp((alt - 220.0) / 3280.0, 0.0, 1.0)
            local tilt = frac * (25.0 * DEG2RAD)
            local ct, st = cos(tilt), sin(tilt)
            des_x = urx * ct + uex * st
            des_y = ury * ct + uey * st
            des_z = urz * ct + uez * st
        elseif alt < 24000.0 and v_air_mag > 10.0 then
            local p_in = 1.0 / sqrt(v_air_x * v_air_x + v_air_y * v_air_y)
            des_x, des_y, des_z = v_air_x * p_in, v_air_y * p_in, 0.0
        else
            local h_frac = clamp((alt - 24000.0) / 52000.0, 0.0, 1.0)
            local elev = (40.0 - 26.0 * h_frac) * DEG2RAD -- 40 deg -> 14 deg above horizontal
            local ce, se = cos(elev), sin(elev)
            des_x = uex * ce + urx * se
            des_y = uey * ce + ury * se
            des_z = uez * ce + urz * se
        end

        if s_t_s1_lox.fill_fraction < 0.008 or s_t_s1_ch4.fill_fraction < 0.008 then
            c_thr["s1_eng_cluster"] = 0.0
            c_sht["s1_eng_cluster"] = true
            cmd.fire_stage(1) -- STAGE_SEP
            stage_sep_met = met
            phase = 2
            active_stage = 0
        end

    elseif phase == 2 then
        local inv_v = 1.0 / max(1.0, sqrt(vx * vx + vy * vy))
        des_x, des_y, des_z = vx * inv_v, vy * inv_v, 0.0
        if (met - stage_sep_met) >= 1.5 then
            cmd.fire_stage(2) -- S2_IGNITION
            phase = 3
        end

    elseif phase == 3 then
        active_stage = 2
        if not fairing_jettisoned and alt > 105000.0 then
            cmd.fire_stage(3) -- FAIRING_JETTISON
            fairing_jettisoned = true
        end

        -- Closed-loop vacuum guidance targeting 200 km circular orbit (alt -> 200 km, vr -> 0, vh -> V_CIRC)
        local g_eff = (MU_EARTH * inv_r * inv_r) - (vh * vh) * inv_r
        local dv_rem = V_CIRC - vh
        local a_t = max(ins_a_thrust, 7.5)
        local t_go = clamp(dv_rem / a_t, 5.0, 260.0)

        local alt_err = TARGET_ALT - alt
        local vr_des = clamp(1.35 * alt_err / max(t_go, 18.0), -180.0, 420.0)
        if dv_rem < 1500.0 then
            -- Terminal altitude & zero-radial-velocity circularization lock
            vr_des = clamp(0.05 * alt_err, -120.0, 120.0)
        end
        local ar_des = clamp(0.24 * (vr_des - vr), -7.5, 7.5)
        local sin_theta = clamp((g_eff + ar_des) / a_t, -0.55, 0.55)
        local cos_theta = sqrt(max(0.0, 1.0 - sin_theta * sin_theta))

        des_x = uex * cos_theta + urx * sin_theta
        des_y = uey * cos_theta + ury * sin_theta
        des_z = uez * cos_theta + urz * sin_theta

        local thr = (dv_rem < 150.0) and 0.35 or 1.0
        c_thr["s2_eng_vac"] = thr

        -- Compute vis-viva orbital elements for pinpoint SECO
        local v2 = vx * vx + vy * vy + vz * vz
        local eps = 0.5 * v2 - MU_EARTH * inv_r
        local orbit_done = false
        if eps < -1.0 then
            local hz = rx * vy - ry * vx
            local hx = ry * vz - rz * vy
            local hy = rz * vx - rx * vz
            local ex = (vy * hz - vz * hy) / MU_EARTH - urx
            local ey = (vz * hx - vx * hz) / MU_EARTH - ury
            local ez = (vx * hy - vy * hx) / MU_EARTH - urz
            local ecc = sqrt(ex * ex + ey * ey + ez * ez)
            if ecc < 0.999 then
                local a = -MU_EARTH / (2.0 * eps)
                local h_apo = a * (1.0 + ecc) - R_EARTH
                local h_peri = a * (1.0 - ecc) - R_EARTH
                if (h_peri >= 196000.0 and h_apo >= 198000.0 and ecc < 0.008)
                   or (vh >= V_CIRC - 2.0 and alt >= 192000.0 and alt <= 212000.0) then
                    orbit_done = true
                    cmd.log("seco_apo_km", h_apo * 0.001)
                    cmd.log("seco_peri_km", h_peri * 0.001)
                end
            end
        end

        if orbit_done or s_t_s2_lox.fill_fraction < 0.002 or s_t_s2_ch4.fill_fraction < 0.002 then
            c_thr["s2_eng_vac"] = 0.0
            c_sht["s2_eng_vac"] = true
            phase = 4
            active_stage = 0
        end
    end

    -- 3. Body-frame quaternion pointing error & PD TVC/RCS attitude control
    local inv_dn = 1.0 / sqrt(des_x * des_x + des_y * des_y + des_z * des_z)
    des_x, des_y, des_z = des_x * inv_dn, des_y * inv_dn, des_z * inv_dn

    -- Rotate des Inertial -> Body using conj(q) = (qw, -qx, -qy, -qz)
    local tx = 2.0 * (-qy * des_z + qz * des_y)
    local ty = 2.0 * (-qz * des_x + qx * des_z)
    local tz = 2.0 * (-qx * des_y + qy * des_x)
    local dy_b = des_y + qw * ty + (-qz * tx + qx * tz)
    local dz_b = des_z + qw * tz + (-qx * ty + qy * tx)

    local err_yaw   = -dz_b
    local err_pitch =  dy_b

    if active_stage == 1 then
        c_g1.pitch_rad = clamp(2.8 * err_pitch - 1.6 * gz_b, -0.122, 0.122)
        c_g1.yaw_rad   = clamp(2.8 * err_yaw   - 1.6 * gy_b, -0.122, 0.122)
        c_rcs.x = clamp(-1.5 * gx_b, -1.0, 1.0)
    elseif active_stage == 2 then
        c_g2.pitch_rad = clamp(2.2 * err_pitch - 1.5 * gz_b, -0.087, 0.087)
        c_g2.yaw_rad   = clamp(2.2 * err_yaw   - 1.5 * gy_b, -0.087, 0.087)
        c_rcs.x = clamp(-1.5 * gx_b, -1.0, 1.0)
    else
        c_rcs.x = clamp(-1.5 * gx_b, -1.0, 1.0)
        c_rcs.y = clamp(2.0 * err_yaw   - 1.5 * gy_b, -1.0, 1.0)
        c_rcs.z = clamp(2.0 * err_pitch - 1.5 * gz_b, -1.0, 1.0)
    end
end
