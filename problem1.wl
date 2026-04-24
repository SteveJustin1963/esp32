



(* Part 1: Gamma reflection formula - Γ(1/4)·Γ(3/4) *)                                                                                                                    
  p1result = Gamma[1/4] * Gamma[3/4];          
  p1simplified = Pi / Sin[Pi/4];                                                                                                                                            
  Print["Γ(1/4)·Γ(3/4) = ", N[p1result, 20]]                                                                                                                                
  Print["π/sin(π/4)    = ", N[p1simplified, 20]]                                                                                                                            
  Print["Equal: ", FullSimplify[p1result == p1simplified]]                                                                                                                  
                                                                                                                                                                            
  (* Part 2: Basel-style — ζ(4) *)                                                                                                                                          
  p2exact = Sum[1/n^4, {n, 1, Infinity}]                          
  p2verify = FullSimplify[p2exact == Pi^4/90]                                                                                                                               
  Print["ζ(4) = ", p2exact, "  verified: ", p2verify]             
                                                                                                                                                                            
  (* Part 3: Nonlinear pendulum period with amplitude θ₀ = π/3 *)                                                                                                           
  (* Period T = 4√(L/g) · K(sin(θ₀/2))  where K is complete elliptic integral of 1st kind *)                                                                                
  theta0 = Pi/3;                                                                                                                                                            
  k = Sin[theta0/2];                                              
  T = 4 * EllipticK[k^2];   (* assuming L/g = 1 *)                                                                                                                          
  Print["Exact period (L/g=1): T = 4·K(sin²(π/6)) = ", FullSimplify[T]]                                                                                                     
  Print["Numerical: ", N[T, 10]]                                                                                                                                            
  Print["vs small-angle 2π = ", N[2*Pi, 10]]                                                                                                                                
                                                                                                                                                                            
  (* Part 4: Primes p < 500 with p ≡ 1 (mod 4) and two-square representations *)                                                                                            

 primes1mod4 = Select[Select[Range[2,500], PrimeQ], Mod[#, 4] == 1 &];
  Do[                                                                                                                                                                       
    rep = PowersRepresentations[p, 2, 2];
    Print[p, " = ", rep[[1,1]], "^2 + ", rep[[1,2]], "^2"],                                                                                                                 
    {p, primes1mod4}                                                                                                                                                        
  ] 
