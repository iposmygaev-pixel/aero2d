#include <stdio.h>
#include "cgnslib.h"
int main(){
 int fn,B,Z,S,BC,Z2;
 /* unstructured MIXED: 2x1 unit squares split: quad [0,1]x[0,1] + two tris on [1,2]x[0,1] */
 if(cg_set_file_type(CG_FILE_HDF5)) cg_error_exit();
 if(cg_open("ext.cgns",CG_MODE_WRITE,&fn)) cg_error_exit();
 cg_base_write(fn,"Base",2,2,&B);
 cgsize_t size[3]={6,3,0};
 cg_zone_write(fn,B,"Unst",size,CGNS_ENUMV(Unstructured),&Z);
 double x[6]={0,1,2,0,1,2}, y[6]={0,0,0,1,1,1};
 int C; cg_coord_write(fn,B,Z,CGNS_ENUMV(RealDouble),"CoordinateX",x,&C); cg_coord_write(fn,B,Z,CGNS_ENUMV(RealDouble),"CoordinateY",y,&C);
 cgsize_t mixed[]={CGNS_ENUMV(QUAD_4),1,2,5,4, CGNS_ENUMV(TRI_3),2,3,6, CGNS_ENUMV(TRI_3),2,6,5};
 cgsize_t off[]={0,5,9,13};
 if(cg_poly_section_write(fn,B,Z,"Cells",CGNS_ENUMV(MIXED),1,3,0,mixed,off,&S)) cg_error_exit();
 cgsize_t bars[]={1,2, 2,3, 3,6, 6,5, 5,4, 4,1};
 cg_section_write(fn,B,Z,"Edges",CGNS_ENUMV(BAR_2),4,9,0,bars,&S);
 cgsize_t lst[]={4,5,6,7,8}; /* element-based: right side etc */
 cg_boco_write(fn,B,Z,"outer",CGNS_ENUMV(BCFarfield),CGNS_ENUMV(PointList),5,lst,&BC);
 cg_boco_gridlocation_write(fn,B,Z,BC,CGNS_ENUMV(EdgeCenter));
 cgsize_t vl[]={1,4}; /* vertex-based: left edge nodes 1 and 4 */
 cg_boco_write(fn,B,Z,"left",CGNS_ENUMV(BCWall),CGNS_ENUMV(PointList),2,vl,&BC);
 /* structured zone 3x2 vertices placed at x in [2,4] */
 cgsize_t ss[6]={3,2,2,1,0,0};
 cg_zone_write(fn,B,"Str",ss,CGNS_ENUMV(Structured),&Z2);
 double sx[6]={2,3,4,2,3,4}, sy[6]={0,0,0,1,1,1};
 cg_coord_write(fn,B,Z2,CGNS_ENUMV(RealDouble),"CoordinateX",sx,&C); cg_coord_write(fn,B,Z2,CGNS_ENUMV(RealDouble),"CoordinateY",sy,&C);
 cgsize_t pr[4]={3,1,3,2}; /* imax side */
 cg_boco_write(fn,B,Z2,"right",CGNS_ENUMV(BCOutflow),CGNS_ENUMV(PointRange),2,pr,&BC);
 cgsize_t pr2[4]={1,1,3,1}; /* jmin */
 cg_boco_write(fn,B,Z2,"bottom",CGNS_ENUMV(BCSymmetryPlane),CGNS_ENUMV(PointRange),2,pr2,&BC);
 cg_close(fn); printf("ok\n"); return 0;}
