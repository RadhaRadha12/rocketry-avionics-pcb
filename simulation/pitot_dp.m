function dp = pitot_dp(h, v)
%PITOT_DP Pressure a pitot-static probe reads (total minus static) [Pa] (added Dec 2026).
%   Uses the subsonic compressible (isentropic) formula, which is what the
%   MS4525DO actually measures; at Mach 0.6 it is ~9 % above 0.5*rho*v^2.
%   Standard atmosphere for p(h), T(h). Zero while descending (pitot faces up).
    h  = max(h, 0);
    p  = 101325*(1 - 2.25577e-5*h)^5.25588;     % static pressure [Pa]
    T  = 288.15 - 0.0065*h;                      % temperature [K]
    M  = max(v, 0)/sqrt(1.4*287.053*T);          % Mach number
    dp = p*((1 + 0.2*M^2)^3.5 - 1);
end
