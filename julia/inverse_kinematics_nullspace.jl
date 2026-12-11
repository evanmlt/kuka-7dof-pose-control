using LinearAlgebra
using Plots

# Dossier contenant la librairie remoteApi de CoppeliaSim (remoteApi.dll / .so)
PATHCSIM = get(ENV, "PATHCSIM", @__DIR__)
include(joinpath(@__DIR__, "lib-robotique.jl"))
include(joinpath(@__DIR__, "lib-CSim.jl"))

function inverse_kinematics_pos(rob, T_des, q0; θmin, θmax, alpha, max_iter=5000, tol=1e-5, lambda=1e-2,kp=2.0, ko=2.0, dt=0.05)
    q = copy(q0)
    pd = T_des[1:3,4]
    Rd = T_des[1:3,1:3]

    q_traj = zeros(length(q0), max_iter)
    p_traj = zeros(3, max_iter)
    eps0_traj = zeros(length(q0), max_iter)  # stockage epsilon0

    ep_last = zeros(3)
    e_last  = zeros(6)

    for k in 1:max_iter
        T = MGD(q, rob)
        p = T[1:3,4]
        R = T[1:3,1:3]

        ep = pd - p
        eR = orientation_error(Rd, R)
        e = vcat(ep, eR)


        q_traj[:,k] = q
        p_traj[:,k] = p

        J = Jacobian(q, rob, p)
        A = J*J' + lambda^2*I(6)
        Jplus = J' * inv(A)

        K = Diagonal([kp,kp,kp,ko,ko,ko])

        #terme noyau (normalisé)
        gϕ = grad_phi(q, θmin, θmax)
        if norm(gϕ) > 1e-6
            gϕ = gϕ / norm(gϕ)
        end
        P = I(length(q0)) - Jplus*J
        ε0 = P * (alpha * gϕ)
        eps0_traj[:,k] = ε0

        dq = Jplus * (K*e) + ε0
        q += dt * dq

        if norm(e) < tol
            return q, q_traj[:,1:k], p_traj[:,1:k], eps0_traj[:,1:k]
        end
    end
    println("Warning: IK did not converge, ||ep|| = ", norm(ep_last), "   ||e|| = ", norm(e_last))
    return q, q_traj, p_traj, eps0_traj
end


#Programme principal
clientID = startsimulation(simx_opmode_oneshot)
println(clientID==0 ? "Connexion établie" : "Erreur connexion")
init_pos()
rob = CreateRobotKukaLwr()

θinit = [0.143019, -0.109465, -0.011994, -1.1788, -0.154233, 0.93555, 0.264868]
pB = [-0.3668, -0.0379, 0.5]

ϕ, θ, ψ = π/12, π/6, 0.0
Rd = Rotz(ϕ)*Roty(θ)*Rotx(ψ)
Td = zeros(4,4); Td[4,4]=1.0
Td[1:3,1:3] = Rd
Td[1:3,4] = pB

θmin = deg2rad.([-170,-120,-170,-120,-170,-120,-170])
θmax = deg2rad.([170,120,170,120,170,120,170])

#MCI sans noyau (alpha=0)
qf0, q_traj0, p_traj0, eps0_0 = inverse_kinematics_pos(
    rob, Td, θinit; θmin=θmin, θmax=θmax, alpha=0.0
)

#MCI avec noyau (alpha>0)
qf1, q_traj1, p_traj1, eps0_1 = inverse_kinematics_pos(
    rob, Td, θinit; θmin=θmin, θmax=θmax, alpha=0.05
)

println("Position initiale du robot = ", round.(MGD(θinit, rob)[1:3,4], digits=4))
println("Position désirée pB = ", pB)
println("Orientation désirée Td = ", round.(Td[1:3,1:3], digits=4))

#Animation du robot (sans noyau)
for k in 1:size(q_traj0,2)
    setjointposition(clientID, q_traj0[:,k], 7, 0, objectname_kuka)
    sleep(0.02)
end

Tfinal = MGD(qf0, rob)
println("Position finale sans noyau= ", round.(Tfinal[1:3,4],digits=4))
println("Orientation finale sans noyau = ", round.(Tfinal[1:3,1:3], digits=4))


#Reset à la position initiale
setjointposition(clientID, θinit, 7, 0, objectname_kuka)
sleep(1.0)

#Animation du robot (avec noyau)
for k in 1:size(q_traj1,2)
    setjointposition(clientID, q_traj1[:,k], 7, 0, objectname_kuka)
    sleep(0.02)
end

Tfinal = MGD(qf1, rob)
println("Position finale avec noyau = ", round.(Tfinal[1:3,4],digits=4))
println("Orientation finale avec noyau = ", round.(Tfinal[1:3,1:3], digits=4))

stopsimulation(clientID, simx_opmode_oneshot)

#Graphiques
t0 = 1:size(q_traj0,2)
t1 = 1:size(q_traj1,2)

#Trajectoires articulaires
fig_q = plot(title="Trajectoires articulaires", xlabel="Itérations", ylabel="q (rad)")
for i in 1:7
    plot!(fig_q, t0, q_traj0[i,:], lw=2, label="q$i α=0")
    plot!(fig_q, t1, q_traj1[i,:], lw=2, ls=:dash, label="q$i α>0")
end
display(fig_q)

#Trajectoires cartésiennes
fig_xyz = plot(t0, p_traj0[1,:], lw=2, label="x α=0")
plot!(fig_xyz, t0, p_traj0[2,:], lw=2, label="y α=0")
plot!(fig_xyz, t0, p_traj0[3,:], lw=2, label="z α=0")
plot!(fig_xyz, t1, p_traj1[1,:], lw=2, ls=:dash, label="x α>0")
plot!(fig_xyz, t1, p_traj1[2,:], lw=2, ls=:dash, label="y α>0")
plot!(fig_xyz, t1, p_traj1[3,:], lw=2, ls=:dash, label="z α>0")
xlabel!(fig_xyz, "Itérations"); ylabel!(fig_xyz, "Position (m)")
title!(fig_xyz, "Trajectoire cartésienne de l'effecteur")
display(fig_xyz)

#Norme du vecteur ε0
# Normes epsilon0
norm_eps0_0 = [norm(eps0_0[:,k]) for k in 1:size(eps0_0,2)]
norm_eps0_1 = [norm(eps0_1[:,k]) for k in 1:size(eps0_1,2)]

fig_eps = plot(1:length(norm_eps0_0),norm_eps0_0,lw=2,label="‖ε₀‖  α = 0",xlabel="Itérations",ylabel="Norme",title="Norme du vecteur ε₀ (comparaison)")
plot!(fig_eps,1:length(norm_eps0_1),norm_eps0_1,lw=2,label="‖ε₀‖  α > 0")
display(fig_eps)




#=
#mvt de trajectoire
function move_z_only_VREP(clientID, rob, q_start, Δz; steps=200, sleep_dt=0.01)
    # pose initiale
    T_init = MGD(q_start, rob)
    T_target = copy(T_init)
    T_target[3,4] += Δz

    θmin = [-170, -120, -170, -120, -170, -120, -170]
    θmax = [ 170,  120,  170,  120,  170,  120,  170]
    θmoy = (θmax .+ θmin) ./ 2

    q = copy(q_start)

    q_traj = zeros(7, steps)
    p_traj = zeros(3, steps)   # x, y, z

    k = 1

    for α in range(0, 1; length=steps)
        T_interp = copy(T_init)
        T_interp[3,4] = (1-α)*T_init[3,4] + α*T_target[3,4]

        q = inverse_kinematics_pos(rob, T_interp, q; θmin, θmax, alpha=0.1, max_iter=50, tol=1e-6, lambda=1e-2)        

        setjointposition(clientID, q, 7, 0, objectname_kuka)

            #stockage
            q_traj[:, k] = q
            p = MGD(q, rob)[1:3,4]
            p_traj[:, k] = p
            k += 1

        sleep(sleep_dt)
    end
    return q, q_traj, p_traj
end
=#