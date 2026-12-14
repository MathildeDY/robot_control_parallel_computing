using Optim
using LinearAlgebra
using JuMP
using Ipopt
using Statistics
using SharedArrays

 #connexion avec VREP
PATHCSIM="P:\\MEA5\\Modelisation_PF\\TP2_cmd_parallele";
include("P:\\MEA5\\Modelisation_PF\\TP2_cmd_parallele\\lib-robotique.jl")
include("P:\\MEA5\\Modelisation_PF\\TP2_cmd_parallele\\Lib-CSim.jl")

global clientID=startsimulation(simx_opmode_oneshot) # On lance une instance de connexion avec VREP

if clientID==0 println("Connexion établie")
    else println("Erreur de connexion")
end

function init_pos()
    qinit=[0.0,0.0,0.0,0.0,0.0,0.0,0.0]
    setjointposition(clientID,qinit,7,0,objectname_kuka)
    sleep(1)
    θ0=[0.3029154865368176, -0.17458272378848924, -0.15937731710095704, -1.3445489843065805, -0.02554540781307999, 0.3003238577461068, 0.0]
    setjointposition(clientID,θ0,7,0,objectname_kuka)
    sleep(1)
end

T7=zeros(4,4);
init_pos()

global rob=CreateRobotKukaLwr();

theta0=[ 0.3029154865368176, -0.17458272378848924, -0.15937731710095704, -1.3445489843065805, -0.02554540781307999, 0.3003238577461068, 0.0];
global Pos_init=[-0.3668,-0.0379,0.8634];
global Pref=[0.15,-0.0379,0.5];
thetamin=[-1.2, -1.2, -1.2, -1.2, -1.2, -1.2, -1.2];
thetamax=[1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];

# Déterminer theta0 (formule dans l'énoncé)
function f(x)
    T = MGD(x, rob)
    pos = T[1:3, 4] # Extraction de la position
    return norm(Pref - pos)^2
end

# MGI et envoi au robot
function f_mgi(x, pos_ref)
    T = MGD(x, rob)
    pos = T[1:3, 4]
    return norm(pos_ref - pos)^2
end

# Clipper theta0 strictement à l'intérieur des bornes
epsilon = 0.01  # marge par rapport aux bornes
theta0_clipped = clamp.(theta0, thetamin .+ epsilon, thetamax .- epsilon)

#@time results = optimize(f_mgi, theta0, LBFGS())
@time results=optimize(f,thetamin, thetamax, theta0_clipped, IPNewton() )

global theta=Optim.minimizer(results)

function trajectory_optimization(pa, pb, circle_center1, R1, circle_center2, R2)
    # Point départ (pa) et point arrivée (pb)
    x_a, z_a = pa
    x_b, z_b = pb
    x_c1, z_c1 = circle_center1
    x_c2, z_c2 = circle_center2

    model = Model(Ipopt.Optimizer)
    set_silent(model)

    # coefficients du polynôme de degré 5
    @variable(model, c[1:6])

    # points pour évaluer la courbure et l'évitement
    x_samples = collect(range(x_a, x_b, length=50))

    # Objectif : minimiser la courbure
    @NLobjective(model, Min,
        # Dérivée seconde : z''(x) = 2*c3 + 6*c4*x + 12*c5*x² + 20*c6*x³
        sum((2*c[3] + 6*c[4]*x_samples[i] +
             12*c[5]*x_samples[i]^2 +
             20*c[6]*x_samples[i]^3)^2 #^2 pour garder une solution positive
            for i in 1:50)) # car X discrétisé sur 50 points

    # Contraintes de passage aux points de départ et d'arrivée
    @constraint(model, c[1] + c[2]*x_a + c[3]*x_a^2 + c[4]*x_a^3 + c[5]*x_a^4 + c[6]*x_a^5 == z_a)
    @constraint(model, c[1] + c[2]*x_b + c[3]*x_b^2 + c[4]*x_b^3 + c[5]*x_b^4 + c[6]*x_b^5 == z_b)

    # Marge de sécurité
    marge = 0.03  # 3cm de marge supplémentaire

    # Evitement pour chaque point échantillonné
    for i in 1:length(x_samples)
        xi  = x_samples[i]
        xi2 = xi^2
        xi3 = xi^3
        xi4 = xi^4
        xi5 = xi^5
        # on calcule la distance point - centre de l'obstacle : d² = (x - xc)² + (z(x) - zc)²
        @NLconstraint(model,
            (xi - x_c1)^2 + (c[1] + c[2]*xi + c[3]*xi2 +
            c[4]*xi3 + c[5]*xi4 + c[6]*xi5 - z_c1)^2 >= (R1 + marge)^2)
        @NLconstraint(model,
            (xi - x_c2)^2 + (c[1] + c[2]*xi + c[3]*xi2 +
            c[4]*xi3 + c[5]*xi4 + c[6]*xi5 - z_c2)^2 >= (R2 + marge)^2)
            
    end

    optimize!(model)
    return value.(c)
end

# Appel
pa = (Pos_init[1], Pos_init[3])  # (-0.3668, 0.8634)
pb = (Pref[1],     Pref[3])      # ( 0.15,   0.5)

@time c_opt = trajectory_optimization(pa, pb, (-0.15, 0.5), 0.15, (0.0, 0.0), 0.2)

# Points du chemin
global N = 200
global x_path = collect(range(Pos_init[1], Pref[1], length=N))
global poly5(c, x) = c[1] + c[2]*x + c[3]*x^2 + c[4]*x^3 + c[5]*x^4 + c[6]*x^5
global z_path_tmp = [poly5(c_opt, x) for x in x_path]
global z_path = z_path_tmp

global epsilon = 0.01
global theta_courant = (clamp.(theta0, thetamin .+ epsilon, thetamax .- epsilon))

# Limites réelles du Kuka (tableau DH annexe) pour réduire l'erreur de pos sur Coppelia
global thetamin_reel = [-170, -120, -170, -120, -170, -120, -170] .* π/180
global thetamax_reel = [ 170,  120,  170,  120,  170,  120,  170] .* π/180

# Affichage tracé évitement
# using Plots

# theta_circ = range(0, 2π, length=100)

# # Cercles obstacles
x_obs1 = -0.15 .+ 0.15 .* cos.(theta_circ)
z_obs1 =  0.5  .+ 0.15 .* sin.(theta_circ)
x_obs2 =  0.0  .+ 0.2  .* cos.(theta_circ)
z_obs2 =  0.0  .+ 0.2  .* sin.(theta_circ)

plot(x_path, z_path,
    label="Trajectoire", color=:blue, linewidth=2,
    xlabel="x(m)", ylabel="z(m)",
    title="Chemin évitant 2 obstacles",
    legend=:topright)

# Points départ/arrivée
scatter!([Pos_init[1], Pref[1]], [Pos_init[3], Pref[3]],
    label="Points départ/arrivée", color=:red, markersize=8)

# Centres des obstacles
scatter!([-0.15, 0.0], [0.5, 0.0],
    label="Centre du cercle", color=:green, markersize=8)

# Obstacles
plot!(x_obs1, z_obs1, label="Obstacle 1", color=:orange, linestyle=:dash)
plot!(x_obs2, z_obs2, label="Obstacle 2", color=:red,    linestyle=:dash)

println("\n=== Envoi du chemin au robot ===")
for i in 1:N
    # On utilise directement les points du chemin déjà calculés
    pos_ref = [x_path[i], Pos_init[2], z_path[i]]

    res = optimize(x -> f_mgi(x, pos_ref),
               thetamin_reel, thetamax_reel,
               clamp.(theta_courant, thetamin_reel .+ epsilon, thetamax_reel .- epsilon),
               IPNewton())

    global theta_courant = Optim.minimizer(res)

    setjointposition(clientID, theta_courant, 7, 0, objectname_kuka)
    sleep(0.1)

    if i % 20 == 0
        println("Point ", i, "/", N, " - pos = ", round.(pos_ref, digits=3))
    end
end

println("Mouvement terminé !")
stopsimulation(clientID, simx_opmode_oneshot)