/*
 * simplegrid.h
 *
 * Purpose: simple graph, grid
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

/*
 * graph representation
 *
 * a : up
 * b : right
 * c : down
 * d : left
 * e : up & right
 * f : up & down
 * g : up & left
 * h : right & down
 * i : right & left
 * j : down & left
 * k : up & right & down
 * l : right & down & left
 * m : down & left & up
 * n : left & up & right
 * o : all
 * . : all
 * @ : object
 * T : object
 */


#pragma once
#include "lns2_grid.h"

class LNS2_PREFIX_SimpleGrid : public LNS2_PREFIX_Grid {
protected:
  std::string filename;

  void init();
  void setBasicParams();
  void createNodes();
  void createEdges();
  virtual void setStartGoal();

public:
  LNS2_PREFIX_SimpleGrid(std::string _filename);
  LNS2_PREFIX_SimpleGrid(std::string _filename, std::mt19937* _MT);
  ~LNS2_PREFIX_SimpleGrid();

  // for iterative LNS2_PREFIX_MAPF
  virtual LNS2_PREFIX_Node* getNewGoal(LNS2_PREFIX_Node* v);

  std::string getMapName() { return filename; }

  std::string logStr();
};
