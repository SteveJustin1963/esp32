

The encoding is still garbled despite the LANG fix — that's a terminal font/locale issue, not Wolfram.


Also — your terminal has a UTF-8 encoding issue. All the Î, Ï, Â garbage is Γ, π, · being mangled. Fix with:                                                              
                                                                                                                                                                            
LANG=en_US.UTF-8 wolframscript -file problem1.wl   

 All results vs expectations:                                                                                                                                              
   
  ┌──────┬───────────────────────────────────┬──────────────┬──────────────────┐                                                                                            
  │ Part │             Expected              │     Got      │      Match       │
  ├──────┼───────────────────────────────────┼──────────────┼──────────────────┤                                                                                            
  │ 1    │ π√2 ≈ 4.44288...                  │ 4.44288... ✓ │ Perfect          │
  ├──────┼───────────────────────────────────┼──────────────┼──────────────────┤
  │ 2    │ π⁴/90                             │ π⁴/90 ✓      │ Perfect          │                                                                                            
  ├──────┼───────────────────────────────────┼──────────────┼──────────────────┤
  │ 3    │ ~6.743                            │ 6.7430...    │ Perfect          │                                                                                            
  ├──────┼───────────────────────────────────┼──────────────┼──────────────────┤                                                                                            
  │ 4    │ Every p≡1(mod 4) has unique a²+b² │ All unique ✓ │ Confirmed Fermat │
  └──────┴───────────────────────────────────┴──────────────┴──────────────────┘                                                                                            
                       
  The Part 4 output is actually beautiful — every prime ≡ 1 (mod 4) has exactly one representation as a sum of two squares. That's Fermat's theorem on sums of two squares. 
  Notice the pattern too: as p grows the squares get larger but it's always unique.
                                                                                                                                                                            
  To fix the encoding permanently, add this to your ~/.bashrc:                                                                                                              
   
  export LANG=en_US.UTF-8                                                                                                                                                   
  export LC_ALL=en_US.UTF-8

  Then source ~/.bashrc. The Î Ï Â garbage is because your terminal's locale isn't propagating properly into wolframscript even with the inline LANG= prefix.               
   

