function v = pitot_speed(dp, h)
%PITOT_SPEED Airspeed from a pitot reading, inverse of pitot_dp (added Dec 2026).
    h = max(h, 0);
    p = 101325*(1 - 2.25577e-5*h)^5.25588;
    T = 288.15 - 0.0065*h;
    v = sqrt(1.4*287.053*T) * sqrt(5*((max(dp, 0)/p + 1)^(2/7) - 1));
end
