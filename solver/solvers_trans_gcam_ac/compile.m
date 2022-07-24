
%eigen_dir = 'C:\jizhao\project\Eigen'; 
eigen_dir = '/usr/include/eigen3';

tic; mex(['-I"' eigen_dir '"'],'-O','solver_trans_generic_2ac.cpp'); toc
tic; mex(['-I"' eigen_dir '"'],'-O','solver_trans_case5_2ac.cpp'); toc
tic; mex(['-I"' eigen_dir '"'],'-O','solver_trans_inter_2ac.cpp'); toc
tic; mex(['-I"' eigen_dir '"'],'-O','solver_trans_intra_2ac.cpp'); toc
