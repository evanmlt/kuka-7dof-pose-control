function T = MGD(theta, robot)
    n = length(robot.a);
    T = eye(4);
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
    end
end
