function J = jacobienne(theta, robot, P)
    n = length(theta);
    T = eye(4);
    O = zeros(3, n);
    Z = zeros(3, n);

    Z0 = [0;0;1];
    O0 = [0;0;0];
    Z(:,1) = Z0;
    O(:,1) = O0;

    for i = 1:n
        alpha = robot.a(i);
        d = robot.d(i);
        r = robot.r(i);
        th = theta(i);

        A_i = [cos(th), -sin(th), 0, d;
               sin(th)*cos(alpha), cos(th)*cos(alpha), -sin(alpha), -sin(alpha)*r;
               sin(th)*sin(alpha), cos(th)*sin(alpha), cos(alpha), cos(alpha)*r;
               0, 0, 0, 1];

        T = T * A_i;
        O(:,i) = T(1:3,4);
        Z(:,i) = T(1:3,3);
    end

    Jv = zeros(3,n);
    Jw = zeros(3,n);

    P = P(:);

    for i = 1:n
        Jv(:,i) = cross(Z(:,i), (P - O(:,i)));
        Jw(:,i) = Z(:,i);
    end

    J = [Jv; Jw];
end
