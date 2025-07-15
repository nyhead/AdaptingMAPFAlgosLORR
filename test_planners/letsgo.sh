parallel -j $(nproc) --load 70% --eta \
         --colsep '\t' \
         'bash test_planners/runpl.sh -p {3} -n {2} -f {1} -l {5} -s {4}' \
         :::: test_planners/parameters.tsv