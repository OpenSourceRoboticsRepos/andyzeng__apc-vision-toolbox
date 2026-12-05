// [idx, d2] = knn_nanoflann(ref, query, k)
//   ref: Nx3, query: Mx3 (single or double); returns k x M 1-based indices and squared distances
//   (same layout as MATLAB's internal multiQueryKNNSearchImpl).
#include <octave/oct.h>
#include <nanoflann.hpp>
#include <vector>

struct Cloud {
  std::vector<double> p; size_t n;
  inline size_t kdtree_get_point_count() const { return n; }
  inline double kdtree_get_pt(size_t i, size_t d) const { return p[3*i+d]; }
  template <class B> bool kdtree_get_bbox(B&) const { return false; }
};
typedef nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, Cloud>, Cloud, 3> Tree;

DEFUN_DLD(knn_nanoflann, args, nargout, "[idx,d2] = knn_nanoflann(ref Nx3, query Mx3, k)")
{
  if (args.length() < 2) print_usage();
  Matrix R = args(0).matrix_value(), Q = args(1).matrix_value();
  int k = args.length() > 2 ? args(2).int_value() : 1;
  if (R.columns() != 3 || Q.columns() != 3) error("knn_nanoflann: inputs must be Nx3");
  Cloud c; c.n = R.rows(); c.p.resize(3*c.n);
  for (size_t i = 0; i < c.n; ++i) for (int d = 0; d < 3; ++d) c.p[3*i+d] = R(i,d);
  if ((int)c.n < k) k = c.n;
  Tree tree(3, c, nanoflann::KDTreeSingleIndexAdaptorParams(10));
  tree.buildIndex();
  octave_idx_type m = Q.rows();
  Matrix I(k, m), D(k, m);
  std::vector<size_t> idx(k); std::vector<double> dist(k);
  for (octave_idx_type j = 0; j < m; ++j) {
    double q[3] = {Q(j,0), Q(j,1), Q(j,2)};
    nanoflann::KNNResultSet<double> rs(k); rs.init(idx.data(), dist.data());
    tree.findNeighbors(rs, q, nanoflann::SearchParameters());
    for (int t = 0; t < k; ++t) { I(t,j) = idx[t] + 1; D(t,j) = dist[t]; }
  }
  octave_value_list out; out(0) = I; out(1) = D; return out;
}
