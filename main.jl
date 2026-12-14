using Distributed
addprocs(2) # Ajoute 2 coeurs

@everywhere using Optim
@everywhere using LinearAlgebra
using JuMP
using Ipopt
using Statistics

using SharedArrays

 #connexion avec VREP
PATHCSIM="P:\\MEA5\\Modelisation_PF\\TP2_cmd_parallele";
@everywhere include("P:\\MEA5\\Modelisation_PF\\TP2_cmd_parallele\\lib-robotique.jl")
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

@everywhere global rob=CreateRobotKukaLwr();

theta0=[ 0.3029154865368176, -0.17458272378848924, -0.15937731710095704, -1.3445489843065805, -0.02554540781307999, 0.3003238577461068, 0.0];
@everywhere global Pos_init=[-0.3668,-0.0379,0.8634];
#global Pref=[0.0,-0.0379,0.5]; #a) Position atteignable
#global Pref=[2.0,0.0,0.0]; #b) Position inatteignable
@everywhere global Pref=[0.15,-0.0379,0.5]; # Calcul trajectoire
thetamin=[-1.2, -1.2, -1.2, -1.2, -1.2, -1.2, -1.2];
thetamax=[1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];

# Déterminer theta0 (formule dans l'énoncé)
function f(x)
    T = MGD(x, rob)
    pos = T[1:3, 4] # Extraction de la position
    return norm(Pref - pos)^2
end

# Clipper theta0 strictement à l'intérieur des bornes
epsilon = 0.01  # marge par rapport aux bornes
theta0_clipped = clamp.(theta0, thetamin .+ epsilon, thetamax .- epsilon)

#@time results = optimize(f, theta0, LBFGS())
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
@everywhere global N = 200
@everywhere global x_path = collect(range(Pos_init[1], Pref[1], length=N))
global poly5(c, x) = c[1] + c[2]*x + c[3]*x^2 + c[4]*x^3 + c[5]*x^4 + c[6]*x^5
global z_path_tmp = [poly5(c_opt, x) for x in x_path]
@everywhere global z_path = $z_path_tmp

# MGI et envoi au robot
@everywhere function f_mgi(x, pos_ref)
    T = MGD(x, rob)
    pos = T[1:3, 4]
    return norm(pos_ref - pos)^2
end

@everywhere global epsilon = 0.01
@everywhere global theta_courant = $(clamp.(theta0, thetamin .+ epsilon, thetamax .- epsilon))

# Limites réelles du Kuka (tableau DH annexe) pour réduire l'erreur de pos sur Coppelia
@everywhere global thetamin_reel = [-170, -120, -170, -120, -170, -120, -170] .* π/180
@everywhere global thetamax_reel = [ 170,  120,  170,  120,  170,  120,  170] .* π/180

## Partie 3 : Calcul parallele
global temps = 0.0;
global dt = 0.1;

# Périodes d'échantillonnage
@everywhere global dt_MGI = 0.05
global dt_envoi = 0.02
@everywhere global dt_chemin = 0.2

# Indices des points de la trajectoire
global i_MGI = 1
global i_envoi = 0
@everywhere global indice_chemin = 1

@everywhere global n_MGI = 0 # remplace nouvelle_commande = false

# Tableaux pour comparaison des temps d'éxecution mono et multi coeurs
@everywhere global durees_MGI    = Float64[]
global durees_envoi  = Float64[]
@everywhere global durees_chemin = Float64[]

# Fonctions pour récupération valeurs dans les coeurs
@everywhere get_Pref()   = Pref                  
@everywhere get_theta()  = (theta_courant, n_MGI)
@everywhere get_indice() = indice_chemin          
@everywhere get_durees_MGI()    = durees_MGI
@everywhere get_durees_chemin() = durees_chemin

@everywhere function MGI_Loop_Once(::Timer)
    debut = time()

    pos_ref = remotecall_fetch(get_Pref, 2)
    # Calcul du MGI pour atteindre cette position
    res = optimize(x -> f_mgi(x, pos_ref),thetamin_reel,thetamax_reel,
        clamp.(theta_courant, thetamin_reel .+ epsilon,
                  thetamax_reel .- epsilon),
        IPNewton())

    # Mise à jour de la configuration articulaire globale
    global theta_courant = Optim.minimizer(res)
    global n_MGI += 1;

    # Temps exe
    push!(durees_MGI, time() - debut)

end

global dernier_envoye = 0
function Envoi_Loop_Once(::Timer)

    theta, n = remotecall_fetch(get_theta, 3)

    # On envoie uniquement si nouvelle data MGI
    if n != dernier_envoye

        debut = time()
        # Envoi de la configuration articulaire à CoppeliaSim
        setjointposition(clientID,theta,7,0,objectname_kuka)

        global dernier_envoye = n
        global i_envoi += 1

        # Temps exe
        push!(durees_envoi, time() - debut)
    end
end

@everywhere function Chemin_Loop_Once(::Timer)

    # Vérification de la fin de la trajectoire
    if indice_chemin > N
        return
    end

    debut = time()

    # Calcul de la position désirée à partir du chemin
    global Pref = [x_path[indice_chemin],Pos_init[2],z_path[indice_chemin]]
    # Passage au point suivant
    global indice_chemin += 1

    # Temps exe
    push!(durees_chemin, time() - debut)
end

@everywhere function lancer_MGI()
    global t_MGI = Timer(MGI_Loop_Once, 0, interval = dt_MGI); return nothing
end
@everywhere function lancer_chemin()
    global t_chemin = Timer(Chemin_Loop_Once, 0, interval = dt_chemin); return nothing
end
@everywhere arreter_MGI()    = close(t_MGI)
@everywhere arreter_chemin() = close(t_chemin)

remotecall_fetch(lancer_chemin, 2)
remotecall_fetch(lancer_MGI, 3)
global t_envoi = Timer(Envoi_Loop_Once, 0, interval = dt_envoi)

while remotecall_fetch(get_indice, 2) <= N
    sleep(0.05)
end
sleep(dt_MGI + dt_envoi + 0.1)

remotecall_fetch(arreter_chemin, 2)
remotecall_fetch(arreter_MGI, 3)
close(t_envoi)

println("terminé")

# Arrêt de CoppeliaSim
stopsimulation(clientID, simx_opmode_oneshot)

function afficher_temps(nom, d)
    println(rpad(nom, 8), ": ", length(d), " appels | moyenne = ",
            round(1000*mean(d), digits=2), " ms | max = ",
            round(1000*maximum(d), digits=2), " ms")
end

afficher_temps("MGI",    remotecall_fetch(get_durees_MGI, 3)[2:end])
afficher_temps("Envoi",  durees_envoi)
afficher_temps("Chemin", remotecall_fetch(get_durees_chemin, 2))