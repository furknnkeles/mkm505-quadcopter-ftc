function ref = reference_gen(t, P)
%REFERENCE_GEN  12x1 referans durum vektoru [p; v; eta; omega].
ref = zeros(12,1);
ref(3) = P.z0;
if P.ref_type == 1 && t >= 22
    ref(3) = P.z0 + 1;     % manevra sirasinda yanlis alarm testi
end
end
