#include <calcUtils.h>
#include <pcNode.h>
#include <ocNode.h>
#include <pcStruct.h>
#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=2)
#include <emmintrin.h>
#define PCNODE_USE_SSE2
#endif

CPcNode::CPcNode()
{
    pcNodes=nullptr;
}

CPcNode::CPcNode(CPcStruct* pc,double boxS,const C3Vector& boxCenter,double cellS,int cellPts,const std::vector<double>& points,std::vector<size_t>& ptsOriginalIndices,std::vector<bool>& ptsInvalidityIndicators,const std::vector<unsigned char>& rgbaData,bool rgbForEachPt)
{
    double boxHsp=boxS*double(0.5001);
    pcNodes=nullptr;
    // Compute points relative to this box:
    std::vector<double> points2;
    std::vector<unsigned char> rgbaData2;
    std::vector<size_t> ptsOriginalIndices2;
    for (size_t i=0;i<points.size()/3;i++)
    {
        C3Vector pt(&points[3*i]);
        pt-=boxCenter;
        if ( (fabs(pt(0))<boxHsp)&&(fabs(pt(1))<boxHsp)&&(fabs(pt(2))<boxHsp) )
        {
            points2.push_back(pt(0));
            points2.push_back(pt(1));
            points2.push_back(pt(2));
            ptsOriginalIndices2.push_back(ptsOriginalIndices[i]);
            if (rgbForEachPt)
            {
                rgbaData2.push_back(rgbaData[4*i+0]);
                rgbaData2.push_back(rgbaData[4*i+1]);
                rgbaData2.push_back(rgbaData[4*i+2]);
                rgbaData2.push_back(rgbaData[4*i+3]);
            }
        }
    }
    if (!rgbForEachPt)
    {
        rgbaData2.push_back(rgbaData[0]);
        rgbaData2.push_back(rgbaData[1]);
        rgbaData2.push_back(rgbaData[2]);
        rgbaData2.push_back(rgbaData[3]);
    }
    if (points2.size()>0)
    {
        if ( (boxS>cellS*double(1.001))||(int(points2.size()/3)>cellPts) )
        { // subdivide
            pcNodes=new CPcNode* [8];
            for (size_t i=0;i<8;i++)
                pcNodes[i]=new CPcNode(pc,boxS*0.5,ocNodeTranslations[i]*boxS,cellS,cellPts,points2,ptsOriginalIndices2,ptsInvalidityIndicators,rgbaData2,rgbForEachPt);
        }
        else
        { // we are at a leaf. Populate it
            for (size_t i=0;i<points2.size()/3;i++)
            {
                if (!ptsInvalidityIndicators[ptsOriginalIndices2[i]])
                {
                    ptsInvalidityIndicators[ptsOriginalIndices2[i]]=true;
                    ids.push_back(pc->genId());
                    pts.push_back(points2[3*i+0]);
                    pts.push_back(points2[3*i+1]);
                    pts.push_back(points2[3*i+2]);
                    if (!rgbForEachPt)
                    {
                        rgbas.push_back(rgbaData2[0]);
                        rgbas.push_back(rgbaData2[1]);
                        rgbas.push_back(rgbaData2[2]);
                        rgbas.push_back(rgbaData2[3]);
                    }
                    else
                    {
                        rgbas.push_back(rgbaData2[4*i+0]);
                        rgbas.push_back(rgbaData2[4*i+1]);
                        rgbas.push_back(rgbaData2[4*i+2]);
                        rgbas.push_back(rgbaData2[4*i+3]);
                    }
                }
            }
        }
    }
}

CPcNode::~CPcNode()
{
    if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            delete pcNodes[i];
        delete[] pcNodes;
    }
}

CPcNode* CPcNode::copyYourself() const
{
    CPcNode* newPcNode=new CPcNode();
    if (pts.size()>0)
    {
        newPcNode->pts.assign(pts.begin(),pts.end());
        newPcNode->rgbas.assign(rgbas.begin(),rgbas.end());
        for (size_t i = 0; i < pts.size() / 3; i++)
            newPcNode->ids.push_back(0); // will be generated again when next fetched
    }
    else
    {
        if (pcNodes!=nullptr)
        {
            newPcNode->pcNodes=new CPcNode* [8];
            for (size_t i=0;i<8;i++)
                newPcNode->pcNodes[i]=pcNodes[i]->copyYourself();
        }
    }
    return(newPcNode);
}

void CPcNode::scaleYourself(double f)
{
    if (pts.size()>0)
    {
        for (size_t i=0;i<pts.size();i++)
            pts[i]*=f;
    }
    else
    {
        if (pcNodes!=nullptr)
        {
            for (size_t i=0;i<8;i++)
                pcNodes[i]->scaleYourself(f);
        }
    }
}

void CPcNode::serialize(std::vector<unsigned char>& data) const
{
    int s=int(pts.size());
    pushData(data,&s,sizeof(int));
    if (pts.size()>0)
        pushData(data,&pts[0],pts.size()*sizeof(double));
    data.insert(data.end(),rgbas.begin(),rgbas.end());
    if (pcNodes!=nullptr)
    {
        data.push_back(1);
        for (size_t i=0;i<8;i++)
            pcNodes[i]->serialize(data);
    }
    else
        data.push_back(0);
}

void CPcNode::deserialize(CPcStruct* pc,const unsigned char* data,int& pos)
{
    int ptsize=(reinterpret_cast<const int*>(data+pos))[0];pos+=sizeof(int);
    pts.reserve(pts.size()+size_t(ptsize));
    rgbas.reserve(rgbas.size()+size_t(ptsize/3)*4);
    ids.reserve(ids.size()+size_t(ptsize/3));
    for (int i=0;i<ptsize;i++)
    {
        pts.push_back((reinterpret_cast<const double*>(data+pos))[0]);
        pos+=sizeof(double);
    }
    for (int i=0;i<ptsize/3;i++)
    {
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        ids.push_back(pc->genId());
    }
    if (data[pos++]!=0)
    {
        pcNodes=new CPcNode* [8];
        for (size_t i=0;i<8;i++)
        {
            pcNodes[i]=new CPcNode();
            pcNodes[i]->deserialize(pc,data,pos);
        }
    }
}

void CPcNode::serialize_ver2(std::vector<unsigned char>& data) const
{
    int s=int(pts.size());
    pushData(data,&s,sizeof(int));
    for (size_t i=0;i<pts.size();i++)
        pushData(data,&pts[i],sizeof(double));
    for (size_t i=0;i<rgbas.size()/4;i++)
    {
        data.push_back(rgbas[4*i+0]);
        data.push_back(rgbas[4*i+1]);
        data.push_back(rgbas[4*i+2]);
    }
    if (pcNodes!=nullptr)
    {
        data.push_back(1);
        for (size_t i=0;i<8;i++)
            pcNodes[i]->serialize_ver2(data);
    }
    else
        data.push_back(0);
}

void CPcNode::deserialize_ver2(CPcStruct* pc,const unsigned char* data,int& pos)
{
    int ptsize=(reinterpret_cast<const int*>(data+pos))[0];pos+=sizeof(int);
    pts.reserve(pts.size()+size_t(ptsize));
    rgbas.reserve(rgbas.size()+size_t(ptsize/3)*4);
    ids.reserve(ids.size()+size_t(ptsize/3));
    for (int i=0;i<ptsize;i++)
    {
        pts.push_back((reinterpret_cast<const double*>(data+pos))[0]);
        pos+=sizeof(double);
    }
    for (int i=0;i<ptsize/3;i++)
    {
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        rgbas.push_back(255);
        ids.push_back(pc->genId());
    }
    if (data[pos++]!=0)
    {
        pcNodes=new CPcNode* [8];
        for (size_t i=0;i<8;i++)
        {
            pcNodes[i]=new CPcNode();
            pcNodes[i]->deserialize_ver2(pc,data,pos);
        }
    }
}

void CPcNode::deserialize_float(CPcStruct* pc,const unsigned char* data,int& pos)
{
    int ptsize=(reinterpret_cast<const int*>(data+pos))[0];pos+=sizeof(int);
    pts.resize(ptsize);
    for (int i=0;i<ptsize;i++)
    {
        float a=((float*)(data+pos))[0];
        pts[i]=(double)a;
        pos+=sizeof(float);
    }
    for (int i=0;i<ptsize/3;i++)
    {
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        rgbas.push_back(data[pos++]);
        rgbas.push_back(255);
        ids.push_back(pc->genId());
    }
    if (data[pos++]!=0)
    {
        pcNodes=new CPcNode* [8];
        for (size_t i=0;i<8;i++)
        {
            pcNodes[i]=new CPcNode();
            pcNodes[i]->deserialize_float(pc,data,pos);
        }
    }
}

size_t CPcNode::countCellsWithContent() const
{
    size_t retVal=0;
    if (pcNodes==nullptr)
    {
        if (pts.size()>0)
            retVal=1;
    }
    else
    {
        for (size_t i=0;i<8;i++)
            retVal+=pcNodes[i]->countCellsWithContent();
    }
    return(retVal);
}

void CPcNode::resetAllIds(CPcStruct* pc)
{
    if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            pcNodes[i]->resetAllIds(pc);
    }
    for (size_t i=0;i<ids.size();i++)
        ids[i] = pc->genId();
}

void CPcNode::getDisplayPointsColorsAndIds(CPcStruct* pc,double boxS,const C3Vector& boxCenter,std::vector<float>& thePts,std::vector<unsigned char>& theRgbas,std::vector<unsigned int>& theIds) const
{
    if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            pcNodes[i]->getDisplayPointsColorsAndIds(pc,boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,thePts, theRgbas, theIds);
    }
    for (size_t i=0;i<ids.size();i++)
    {
        unsigned int id = ids[i];
        if (pc->allIds[id])
        { // fetch only new points
            C3Vector pt(&pts[3*i]);
            pt+=boxCenter;
            thePts.push_back((float)pt(0));
            thePts.push_back((float)pt(1));
            thePts.push_back((float)pt(2));
            theRgbas.push_back(rgbas[4*i+0]);
            theRgbas.push_back(rgbas[4*i+1]);
            theRgbas.push_back(rgbas[4*i+2]);
            theRgbas.push_back(rgbas[4*i+3]);
            theIds.push_back(ids[i]);
            pc->allIds[id] = false;
        }
    }
}

void CPcNode::getPointsPosAndRgba_all(double boxS,const C3Vector& boxCenter,std::vector<double>& data) const
{
    if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            pcNodes[i]->getPointsPosAndRgba_all(boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,data);
    }
    for (size_t i=0;i<pts.size()/3;i++)
    {
        C3Vector pt(&pts[3*i]);
        pt+=boxCenter;
        data.push_back(pt(0));
        data.push_back(pt(1));
        data.push_back(pt(2));
        data.push_back(double(rgbas[4*i+0])/double(254.8));
        data.push_back(double(rgbas[4*i+1])/double(254.8));
        data.push_back(double(rgbas[4*i+2])/double(254.8));
        data.push_back(double(rgbas[4*i+3])/double(254.8));
    }
}

void CPcNode::getPointsPosAndRgba_subset(double boxS,const C3Vector& boxCenter,double prop,std::vector<double>& data) const
{
    if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            pcNodes[i]->getPointsPosAndRgba_subset(boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,prop,data);
    }
    double step=(1.0/prop)+double(0.0001);
    for (double fi=0.0;size_t(fi)<pts.size()/3;fi+=step)
    {
        C3Vector pt(&pts[3*size_t(fi)]);
        pt+=boxCenter;
        data.push_back(pt(0));
        data.push_back(pt(1));
        data.push_back(pt(2));
        data.push_back(double(rgbas[4*size_t(fi)+0])/double(254.8));
        data.push_back(double(rgbas[4*size_t(fi)+1])/double(254.8));
        data.push_back(double(rgbas[4*size_t(fi)+2])/double(254.8));
        data.push_back(double(rgbas[4*size_t(fi)+3])/double(254.8));
    }
}

void CPcNode::getOctreeCorners(double boxS,const C3Vector& boxCenter,std::vector<double>& data) const
{
    if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            pcNodes[i]->getOctreeCorners(boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,data);
    }
    for (size_t i=0;i<8;i++)
    {
        C3Vector shift(ocNodeTranslations[i]*boxS*2.0);
        data.push_back(boxCenter(0)+shift(0));
        data.push_back(boxCenter(1)+shift(1));
        data.push_back(boxCenter(2)+shift(2));
    }
}

const double* CPcNode::getPoints(double boxS,const C3Vector& boxCenter,unsigned long long int pcCaching,size_t* ptCnt,C3Vector& totalTransl) const
{
    const double* retVal=nullptr;
    unsigned long long int cellPath=(pcCaching>>6)<<6;
    unsigned long long int cellDepth=pcCaching&63;
    if (cellDepth>0)
    {
        if (pcNodes!=nullptr)
        {
            int index=(cellPath>>(6+(cellDepth-1)*3))&7;
            unsigned long long int _pcCaching=cellPath|(cellDepth-1);
            retVal=pcNodes[index]->getPoints(boxS*0.5,boxCenter+ocNodeTranslations[index]*boxS,_pcCaching,ptCnt,totalTransl);
        }
    }
    else
    {
        if (pts.size()>0)
        {
            totalTransl=boxCenter;
            ptCnt[0]=pts.size()/3;
            return(&pts[0]);
        }
    }
    return(retVal);
}

void CPcNode::add_pts(CPcStruct* pc,double boxS,const C3Vector& boxCenter,double cellS,int cellPts,const std::vector<double>& points,std::vector<size_t>& ptsOriginalIndices,std::vector<bool>& ptsInvalidityIndicators,const std::vector<unsigned char>& rgbaData,bool rgbForEachPt)
{
    double boxHsp=boxS*double(0.5001);
    // Compute points relative to this box:
    std::vector<double> points2;
    std::vector<unsigned char> rgbaData2;
    std::vector<size_t> ptsOriginalIndices2;
    for (size_t i=0;i<points.size()/3;i++)
    {
        C3Vector pt(&points[3*i]);
        pt-=boxCenter;
        if ( (fabs(pt(0))<boxHsp)&&(fabs(pt(1))<boxHsp)&&(fabs(pt(2))<boxHsp) )
        {
            points2.push_back(pt(0));
            points2.push_back(pt(1));
            points2.push_back(pt(2));
            ptsOriginalIndices2.push_back(ptsOriginalIndices[i]);
            if (rgbForEachPt)
            {
                rgbaData2.push_back(rgbaData[4*i+0]);
                rgbaData2.push_back(rgbaData[4*i+1]);
                rgbaData2.push_back(rgbaData[4*i+2]);
                rgbaData2.push_back(rgbaData[4*i+3]);
            }
        }
    }
    if (!rgbForEachPt)
    {
        rgbaData2.push_back(rgbaData[0]);
        rgbaData2.push_back(rgbaData[1]);
        rgbaData2.push_back(rgbaData[2]);
        rgbaData2.push_back(rgbaData[3]);
    }
    if (points2.size()>0)
    {
        if (pts.size()==0)
        {
            if (pcNodes==nullptr)
            { // can we add the points here?
                if ( ((points2.size()/3)<=size_t(cellPts))&&(boxS<cellS*double(1.5)) )
                { // yes
                    for (size_t i=0;i<points2.size()/3;i++)
                    {
                        if (!ptsInvalidityIndicators[ptsOriginalIndices2[i]])
                        {
                            ptsInvalidityIndicators[ptsOriginalIndices2[i]]=true;
                            pts.push_back(points2[3*i+0]);
                            pts.push_back(points2[3*i+1]);
                            pts.push_back(points2[3*i+2]);
                            ids.push_back(pc->genId());
                            if (rgbForEachPt)
                            {
                                rgbas.push_back(rgbaData2[4*i+0]);
                                rgbas.push_back(rgbaData2[4*i+1]);
                                rgbas.push_back(rgbaData2[4*i+2]);
                                rgbas.push_back(rgbaData2[4*i+3]);
                            }
                            else
                            {
                                rgbas.push_back(rgbaData2[0]);
                                rgbas.push_back(rgbaData2[1]);
                                rgbas.push_back(rgbaData2[2]);
                                rgbas.push_back(rgbaData2[3]);
                            }
                        }
                    }
                }
                else
                { // we create new children..
                    pcNodes=new CPcNode* [8];
                    for (size_t i=0;i<8;i++)
                        pcNodes[i]=new CPcNode(pc,boxS*0.5,ocNodeTranslations[i]*boxS,cellS,cellPts,points2,ptsOriginalIndices2,ptsInvalidityIndicators,rgbaData2,rgbForEachPt);
                }
            }
            else
            { // continue exploring...
                for (size_t i=0;i<8;i++)
                    pcNodes[i]->add_pts(pc,boxS*0.5,ocNodeTranslations[i]*boxS,cellS,cellPts,points2,ptsOriginalIndices2,ptsInvalidityIndicators,rgbaData2,rgbForEachPt);
            }
        }
        else
        { // can we add more points to this cell?
            if ( (points2.size()+pts.size())/3<=size_t(cellPts) )
            { // yes, we do it
                for (size_t i=0;i<points2.size()/3;i++)
                {
                    if (!ptsInvalidityIndicators[ptsOriginalIndices2[i]])
                    {
                        ptsInvalidityIndicators[ptsOriginalIndices2[i]]=true;
                        pts.push_back(points2[3*i+0]);
                        pts.push_back(points2[3*i+1]);
                        pts.push_back(points2[3*i+2]);
                        ids.push_back(pc->genId());
                        if (rgbForEachPt)
                        {
                            rgbas.push_back(rgbaData2[4*i+0]);
                            rgbas.push_back(rgbaData2[4*i+1]);
                            rgbas.push_back(rgbaData2[4*i+2]);
                            rgbas.push_back(rgbaData2[4*i+3]);
                        }
                        else
                        {
                            rgbas.push_back(rgbaData2[0]);
                            rgbas.push_back(rgbaData2[1]);
                            rgbas.push_back(rgbaData2[2]);
                            rgbas.push_back(rgbaData2[3]);
                        }
                    }
                }
            }
            else
            { // we have to create children...
                if (!rgbForEachPt)
                { // create individual colors anyway (but same), since we need to also handle previous points:
                    rgbaData2.clear();
                    for (size_t i=0;i<points2.size()/3;i++)
                    {
                        rgbaData2.push_back(rgbaData[0]);
                        rgbaData2.push_back(rgbaData[1]);
                        rgbaData2.push_back(rgbaData[2]);
                        rgbaData2.push_back(rgbaData[3]);
                    }
                }
                rgbaData2.insert(rgbaData2.end(),rgbas.begin(),rgbas.end());
                rgbas.clear();

                points2.insert(points2.end(),pts.begin(),pts.end());
                for (size_t i=0;i<pts.size()/3;i++)
                {
                    ptsOriginalIndices2.push_back(ptsInvalidityIndicators.size());
                    ptsInvalidityIndicators.push_back(false);
                }
                pts.clear();
                pc->remIds(ids);
                ids.clear();
                pcNodes=new CPcNode* [8];
                for (size_t i=0;i<8;i++)
                    pcNodes[i]=new CPcNode(pc,boxS*0.5,ocNodeTranslations[i]*boxS,cellS,cellPts,points2,ptsOriginalIndices2,ptsInvalidityIndicators,rgbaData2,true);
            }
        }
    }
}

bool CPcNode::delete_pts(CPcStruct* pc,double boxS,const C3Vector& boxCenter,const std::vector<double>& points,double proximityTol,int* count)
{
    if ( (pcNodes==nullptr)&&(pts.size()==0) )
        return(true); // nothing to remove, node is empty. Remove this node (maybe)
    double boxHsp=boxS*double(0.5001)+proximityTol;
    // Compute points relative to this box:
    std::vector<double> points2;
    for (size_t i=0;i<points.size()/3;i++)
    {
        C3Vector pt(&points[3*i]);
        pt-=boxCenter;
        if ( (fabs(pt(0))<boxHsp)&&(fabs(pt(1))<boxHsp)&&(fabs(pt(2))<boxHsp) )
        {
            points2.push_back(pt(0));
            points2.push_back(pt(1));
            points2.push_back(pt(2));
        }
    }
    if (points2.size()>0)
    {
        if (pts.size()==0)
        { // no points here
            if (pcNodes==nullptr)
                return(true); // this node could be removed
            else
            { // explore further...
                bool removeChildNodes=true;
                for (size_t i=0;i<8;i++)
                {
                    bool bb=pcNodes[i]->delete_pts(pc,boxS*0.5,ocNodeTranslations[i]*boxS,points2,proximityTol,count);
                    removeChildNodes=removeChildNodes&&bb;
                }
                if (removeChildNodes)
                {
                    for (size_t i=0;i<8;i++)
                        delete pcNodes[i];
                    delete[] pcNodes;
                    pcNodes=nullptr;
                    return(true); // this node could be removed
                }
                else
                    return(false); // keep this node
            }
        }
        else
        { // we have points here that could be removed...
            double dTol=proximityTol*proximityTol;
            for (size_t i=0;i<points2.size()/3;i++)
            {
                C3Vector pt1(&points2[3*i]);
                for (size_t j=0;j<pts.size()/3;j++)
                {
                    C3Vector pt2(&pts[3*j]);
                    pt2-=pt1;
                    double d=pt2(0)*pt2(0)+pt2(1)*pt2(1)+pt2(2)*pt2(2);
                    if (d<dTol)
                    {
                        pts.erase(pts.begin()+3*j,pts.begin()+3*j+3);
                        pc->remId(ids[j]);
                        ids.erase(ids.begin()+j, ids.begin()+j+1);
                        rgbas.erase(rgbas.begin()+4*j,rgbas.begin()+4*j+4);
                        if (count!=nullptr)
                            count[0]++;
                        j--; // reprocess this pos
                    }
                }
                if (pts.size()==0)
                    return(true); // this node could be removed
            }
            return(false); // keep this node
        }
    }
    return(false); // keep this node
}

bool CPcNode::delete_octree(CPcStruct* pc,double pcBoxS,const C3Vector& pcBoxCenter,const C4X4Matrix& pcM,double ocBoxS,const C3Vector& ocBoxCenter,const COcNode* ocNode,const C4X4Matrix& ocM,int* count)
{
    if ( (pcNodes==nullptr)&&(pts.size()==0) )
        return(true); // nothing to remove, node is empty. Remove this node (maybe)
    double pcBoxHsp=pcBoxS*double(0.5001);
    double ocBoxHsp=ocBoxS*double(0.5001);
    C4X4Matrix m1(pcM);
    m1.X+=pcM.M*pcBoxCenter;
    C4X4Matrix m2(ocM);
    m2.X+=ocM.M*ocBoxCenter;
    C4X4Matrix relPcM(m2.getInverse()*m1);
    if (pts.size()==0)
    {
        if (pcNodes!=nullptr)
        {   // we have to continue exploring, maybe.
            if ( (ocNode->ocNodes!=nullptr)||(!ocNode->empty) )
            {
                // Fast check first:
                if (CCalcUtils::doCollide_box_cell(relPcM,C3Vector(pcBoxHsp,pcBoxHsp,pcBoxHsp),ocBoxHsp,true))
                { // now explore large volume first:
                    if ( (pcBoxHsp*pcBoxHsp*pcBoxHsp>ocBoxHsp*ocBoxHsp*ocBoxHsp)||(ocNode->ocNodes==nullptr) )
                    { // explore the point cloud...
                        bool removeChildNodes=true;
                        for (size_t i=0;i<8;i++)
                        {
                            bool bb=pcNodes[i]->delete_octree(pc,pcBoxS*0.5,pcBoxCenter+ocNodeTranslations[i]*pcBoxS,pcM,ocBoxS,ocBoxCenter,ocNode,ocM,count);
                            removeChildNodes=removeChildNodes&&bb;
                        }
                        if (removeChildNodes)
                        {
                            for (size_t i=0;i<8;i++)
                                delete pcNodes[i];
                            delete[] pcNodes;
                            pcNodes=nullptr;
                            return(true); // this node could be removed
                        }
                    }
                    else
                    { // explore the OC tree..
                        for (size_t i=0;i<8;i++)
                        {
                            if (delete_octree(pc,pcBoxS,pcBoxCenter,pcM,ocBoxS*0.5,ocBoxCenter+ocNodeTranslations[i]*ocBoxS,ocNode->ocNodes[i],ocM,count))
                                return(true); // this node could be removed
                        }
                    }
                }
            }
        }
        else
            return(true); // this node could be removed
    }
    else
    { // we have pts here..
        if ( (ocNode->ocNodes!=nullptr)||(!ocNode->empty) )
        {
            // fast check:
            if (CCalcUtils::doCollide_box_cell(relPcM,C3Vector(pcBoxHsp,pcBoxHsp,pcBoxHsp),ocBoxHsp,true))
            {
                if (ocNode->ocNodes==nullptr)
                { // check pts-cell collision and remove pts that collide:
                    for (size_t i=0;i<pts.size()/3;i++)
                    {
                        C3Vector pt(&pts[3*i]);
                        pt*=relPcM;
                        if ( (fabs(pt(0))<ocBoxHsp)&&(fabs(pt(1))<ocBoxHsp)&&(fabs(pt(2))<ocBoxHsp) )
                        {
                            pts.erase(pts.begin()+3*i,pts.begin()+3*i+3);
                            rgbas.erase(rgbas.begin()+4*i,rgbas.begin()+4*i+4);
                            pc->remId(ids[i]);
                            ids.erase(ids.begin()+i, ids.begin()+i+1);
                            if (count!=nullptr)
                                count[0]++;
                            i--; // reprocess this pos
                        }
                    }
                    if (pts.size()==0)
                        return(true); // this node could be removed
                }
                else
                { // continue exploring the oc tree...
                    for (size_t i=0;i<8;i++)
                    {
                        if (delete_octree(pc,pcBoxS,pcBoxCenter,pcM,ocBoxS*0.5,ocBoxCenter+ocNodeTranslations[i]*ocBoxS,ocNode->ocNodes[i],ocM,count))
                            return(true); // this node could be removed
                    }
                }
            }
        }
    }
    return(false); // keep this node
}

bool CPcNode::intersect_pts(CPcStruct* pc,double boxS,const C3Vector& boxCenter,const std::vector<double>& points,double proximityTol)
{
    if ( (pcNodes==nullptr)&&(pts.size()==0) )
        return(true); // nothing to intersect, node is empty. Remove this node (maybe)
    double boxHsp=boxS*double(0.5001)+proximityTol;
    // Compute points relative to this box:
    std::vector<double> points2;
    for (size_t i=0;i<points.size()/3;i++)
    {
        C3Vector pt(&points[3*i]);
        pt-=boxCenter;
        if ( (fabs(pt(0))<boxHsp)&&(fabs(pt(1))<boxHsp)&&(fabs(pt(2))<boxHsp) )
        {
            points2.push_back(pt(0));
            points2.push_back(pt(1));
            points2.push_back(pt(2));
        }
    }
    if (points2.size()>0)
    {
        if (pts.size()==0)
        { // continue exploration... maybe
            if (pcNodes!=nullptr)
            {
                bool removeChildNodes=true;
                for (size_t i=0;i<8;i++)
                {
                    bool bb=pcNodes[i]->intersect_pts(pc,boxS*0.5,ocNodeTranslations[i]*boxS,points2,proximityTol);
                    removeChildNodes=removeChildNodes&&bb;
                }
                if (removeChildNodes)
                {
                    for (size_t i=0;i<8;i++)
                        delete pcNodes[i];
                    delete[] pcNodes;
                    pcNodes=nullptr;
                    return(true); // this node could be removed
                }
                else
                    return(false); // keep this node
            }
            else
                return(true); // this node could be removed
        }
        else
        { //check the points here (cell points vs points2):
            double dTol=proximityTol*proximityTol;
            size_t removableCnt=pts.size()/3;
            std::vector<bool> removableFlags(pts.size()/3,true);
            for (size_t i=0;i<points2.size()/3;i++)
            {
                C3Vector pt1(&points2[3*i]);
                for (size_t j=0;j<pts.size()/3;j++)
                {
                    if (removableFlags[j])
                    {
                        C3Vector pt2(&pts[3*j]);
                        pt2-=pt1;
                        double d=pt2(0)*pt2(0)+pt2(1)*pt2(1)+pt2(2)*pt2(2);
                        if (d<dTol)
                        {
                            removableFlags[j]=false;
                            removableCnt--;
                        }
                    }
                }
            }
            if (removableCnt==pts.size()/3)
            {
                pts.clear();
                rgbas.clear();
                pc->remIds(ids);
                ids.clear();
                return(true); // this node could be removed
            }
            std::vector<double> pts2(pts);
            std::vector<unsigned char> rgbas2(rgbas);
            pts.clear();
            rgbas.clear();
            pc->remIds(ids);
            ids.clear();
            for (size_t i=0;i<removableFlags.size();i++)
            {
                if (!removableFlags[i])
                {
                    pts.push_back(pts2[3*i+0]);
                    pts.push_back(pts2[3*i+1]);
                    pts.push_back(pts2[3*i+2]);
                    ids.push_back(pc->genId());
                    rgbas.push_back(rgbas2[4*i+0]);
                    rgbas.push_back(rgbas2[4*i+1]);
                    rgbas.push_back(rgbas2[4*i+2]);
                    rgbas.push_back(rgbas2[4*i+3]);
                }
            }
            return(false); // keep this node
        }
    }
    // nothing to intersect, remove all points (and this node (maybe))
    if (pts.size() > 0)
    {
        pts.clear();
        rgbas.clear();
        pc->remIds(ids);
        ids.clear();
    }
    else if (pcNodes!=nullptr)
    {
        for (size_t i=0;i<8;i++)
            delete pcNodes[i];
        delete[] pcNodes;
        pcNodes=nullptr;
    }
    return(true);
}

void CPcNode::flagDuplicates(double boxS,const C3Vector& boxCenter,const std::vector<double>& points,const std::vector<size_t>& ptsOriginalIndices,std::vector<bool>& duplicateIndicators,double proximityTol) const
{
    if ( (pcNodes==nullptr)&&(pts.size()==0) )
        return; // no duplicates here
    double boxHsp=boxS*double(0.5001)+proximityTol;
    // Compute points relative to this box:
    std::vector<double> points2;
    std::vector<size_t> ptsOriginalIndices2;
    for (size_t i=0;i<points.size()/3;i++)
    {
        C3Vector pt(&points[3*i]);
        pt-=boxCenter;
        if ( (fabs(pt(0))<boxHsp)&&(fabs(pt(1))<boxHsp)&&(fabs(pt(2))<boxHsp) )
        {
            points2.push_back(pt(0));
            points2.push_back(pt(1));
            points2.push_back(pt(2));
            ptsOriginalIndices2.push_back(ptsOriginalIndices[i]);
        }
    }
    if (points2.size()>0)
    {
        if (pts.size()==0)
        {
            if (pcNodes!=nullptr)
            { // continue exploration..
                for (size_t i=0;i<8;i++)
                    pcNodes[i]->flagDuplicates(boxS*0.5,ocNodeTranslations[i]*boxS,points2,ptsOriginalIndices2,duplicateIndicators,proximityTol);
            }
        }
        else
        { // check duplicates:
            double dTol=proximityTol*proximityTol;
            for (size_t i=0;i<points2.size()/3;i++)
            {
                C3Vector pt1(&points2[3*i]);
                for (size_t j=0;j<pts.size()/3;j++)
                {
                    C3Vector pt2(&pts[3*j]);
                    pt2-=pt1;
                    double d=pt2(0)*pt2(0)+pt2(1)*pt2(1)+pt2(2)*pt2(2);
                    if (d<dTol)
                    {
                        duplicateIndicators[ptsOriginalIndices2[i]]=true;
                        break;
                    }
                }
            }
        }
    }
}

bool CPcNode::getDistance_pt(double boxS,const C3Vector& boxCenter,const C3Vector& point,double& dist,C3Vector* pcMinDistSegPt,unsigned long long int* pcCaching,unsigned long long int pcCachePos) const
{
    bool retVal=false;
    if (dist==0.0)
        return(retVal);
    double pcBoxHsp=boxS*double(0.5001);
    C3Vector relPoint(point-boxCenter);
    double l=relPoint.getLength();
    l-=sqrtf(3*pcBoxHsp*pcBoxHsp);
    if (l<dist)
    { // we could be in that box..
        if (pts.size()==0)
        {
            if (pcNodes!=nullptr)
            { // continue exploration...
                unsigned long long int cellPath=(pcCachePos>>6)<<(6+3);
                unsigned long long int cellDepth=(pcCachePos&63);
                for (size_t i=0;i<8;i++)
                {
                    bool bb=pcNodes[i]->getDistance_pt(boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,point,dist,pcMinDistSegPt,pcCaching,cellPath|(i<<6)|(cellDepth+1));
                    retVal=retVal||bb;
                }
            }
        }
        else
        { // check the points in that cell:
            for (size_t i=0;i<pts.size()/3;i++)
            {
                C3Vector pt(&pts[3*i]);
                double d=(relPoint-pt).getLength();
                if (d<dist)
                {
                    dist=d;
                    if (pcMinDistSegPt!=nullptr)
                        pcMinDistSegPt[0]=boxCenter+pt;
                    retVal=true;
                    if (pcCaching!=nullptr)
                        pcCaching[0]=pcCachePos;
                }
            }
        }
    }
    return(retVal);
}

bool CPcNode::getDistance_seg(double boxS,const C3Vector& boxCenter,const C3Vector& segMiddle,const C3Vector& segHs,double& dist,C3Vector* pcMinDistSegPt,C3Vector* segMinDistSegPt,unsigned long long int* pcCaching,unsigned long long int pcCachePos) const
{
    bool retVal=false;
    if (dist==0.0)
        return(retVal);
    double pcBoxHsp=boxS*double(0.5001);
    C3Vector relSegMiddle(segMiddle-boxCenter);
    double l=relSegMiddle.getLength();
    l=l-sqrtf(3*pcBoxHsp*pcBoxHsp)-segHs.getLength();
    if (l<dist)
    { // we could be in that box..
        if (pts.size()==0)
        {
            if (pcNodes!=nullptr)
            { // continue exploration...
                unsigned long long int cellPath=(pcCachePos>>6)<<(6+3);
                unsigned long long int cellDepth=(pcCachePos&63);
                for (size_t i=0;i<8;i++)
                {
                    bool bb=pcNodes[i]->getDistance_seg(boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,segMiddle,segHs,dist,pcMinDistSegPt,segMinDistSegPt,pcCaching,cellPath|(i<<6)|(cellDepth+1));
                    retVal=retVal||bb;
                }
            }
        }
        else
        { // check the points in that cell:
            for (size_t i=0;i<pts.size()/3;i++)
            {
                C3Vector pt(&pts[3*i]);
                if (CCalcUtils::getDistance_segp_pt(relSegMiddle-segHs,segHs*2.0,pt,dist,segMinDistSegPt))
                {
                    retVal=true;
                    if (pcMinDistSegPt!=nullptr)
                        pcMinDistSegPt[0]=boxCenter+pt;
                    if (segMinDistSegPt!=nullptr)
                        segMinDistSegPt[0]+=boxCenter;
                    if (pcCaching!=nullptr)
                        pcCaching[0]=pcCachePos;
                }
            }
        }
    }
    return(retVal);
}

bool CPcNode::getDistance_tri(double boxS,const C3Vector& boxCenter,const C3Vector& p,const C3Vector& v,const C3Vector& w,double& dist,C3Vector* pcMinDistSegPt,C3Vector* triMinDistSegPt,unsigned long long int* pcCaching,unsigned long long int pcCachePos) const
{
    bool retVal=false;
    if (dist==0.0)
        return(retVal);
    double pcBoxHsp=boxS*double(0.5001);
    C3Vector relP(p-boxCenter);
    double l=relP.getLength();
    l=l-sqrtf(3*pcBoxHsp*pcBoxHsp)-std::max<double>(v.getLength(),w.getLength());
    if (l<dist)
    { // we could be in that box..
        if (pts.size()==0)
        {
            if (pcNodes!=nullptr)
            { // continue exploration...
                unsigned long long int cellPath=(pcCachePos>>6)<<(6+3);
                unsigned long long int cellDepth=(pcCachePos&63);
                for (size_t i=0;i<8;i++)
                {
                    bool bb=pcNodes[i]->getDistance_tri(boxS*0.5,boxCenter+ocNodeTranslations[i]*boxS,p,v,w,dist,pcMinDistSegPt,triMinDistSegPt,pcCaching,cellPath|(i<<6)|(cellDepth+1));
                    retVal=retVal||bb;
                }
            }
        }
        else
        { // check the points in that cell:
            for (size_t i=0;i<pts.size()/3;i++)
            {
                C3Vector pt(&pts[3*i]);
                if (CCalcUtils::getDistance_tri_pt(relP,v,w,pt,dist,triMinDistSegPt))
                {
                    retVal=true;
                    if (pcMinDistSegPt!=nullptr)
                        pcMinDistSegPt[0]=boxCenter+pt;
                    if (triMinDistSegPt!=nullptr)
                        triMinDistSegPt[0]+=boxCenter;
                    if (pcCaching!=nullptr)
                        pcCaching[0]=pcCachePos;
                }
            }
        }
    }
    return(retVal);
}

bool CPcNode::getDistance_shape(double boxS,const C3Vector& boxCenter,const C4X4Matrix& pcM,const CObbStruct* obbStruct,const CObbNode* obb,const C4X4Matrix& shapeM,double& dist,C3Vector* pcMinDistSegPt,C3Vector* shapeMinDistSegPt,unsigned long long int* pcCaching,unsigned long long int pcCachePos,int* obbCaching) const
{
    bool retVal=false;
    if (dist==0.0)
        return(retVal);
    C4X4Matrix pcTr(pcM);
    pcTr.X+=pcM.M*boxCenter;
    C4X4Matrix shapeTr(shapeM*obb->boxM);
    // Make a quick check:
    double d=CCalcUtils::getApproxDistance_box_box(pcTr,C3Vector(boxS*0.5,boxS*0.5,boxS*0.5),shapeTr,obb->boxHs);
    if (d<dist)
    { // we may be closer than dist
        bool exploreObbNode=false;
        if (pcNodes!=nullptr)
        { // PC node can be explored further
            if ( (obb->leafTris!=nullptr)||(boxS*boxS*boxS>obb->boxHs(0)*obb->boxHs(1)*obb->boxHs(2)) )
            { // explore the PC node. Pick the box closer to the OBB box
                C4X4Matrix shapeTrRel(pcTr.getInverse()*shapeTr);
                CFixedVector<std::pair<double,SNodeTranslation>,8> nodesToExplore;
                for (size_t i=0;i<8;i++)
                {
                    SNodeTranslation nodeTranslation;
                    nodeTranslation.transl=ocNodeTranslations[i]*boxS;
                    nodeTranslation.index=i;
                    nodesToExplore.push_back(std::make_pair((nodeTranslation.transl-shapeTrRel.X).getLength(),nodeTranslation));
                }
                std::sort(nodesToExplore.begin(),nodesToExplore.end());
                unsigned long long int cellPath=(pcCachePos>>6)<<(6+3);
                unsigned long long int cellDepth=(pcCachePos&63);
                for (size_t i=0;i<nodesToExplore.size();i++)
                {
                    C3Vector transl(nodesToExplore[i].second.transl);
                    size_t index=nodesToExplore[i].second.index;
                    unsigned long long int _pcCacheValueHere=cellPath|(index<<6)|(cellDepth+1);
                    bool bb=pcNodes[index]->getDistance_shape(boxS*0.5,boxCenter+transl,pcM,obbStruct,obb,shapeM,dist,pcMinDistSegPt,shapeMinDistSegPt,pcCaching,_pcCacheValueHere,obbCaching);
                    retVal=retVal||bb;
                }
            }
            else
                exploreObbNode=true;
        }
        else
        { // PC node can't be explored further
            if (pts.size()>0)
            { // there are points in the PC cell
                if (obb->leafTris==nullptr)
                    exploreObbNode=true;
                else
                { // Check triangles of OBB node vs this voxel's pts
                    C4X4Matrix shapeMRel(pcTr.getInverse()*shapeM);
                    for (size_t i=0;i<obb->leafTris->size();i++)
                    {
                        int ind=3*obb->leafTris[0][i];
                        C3Vector p(&obbStruct->vertices[3*size_t(obbStruct->indices[size_t(ind)+0])+0]);
                        C3Vector v(&obbStruct->vertices[3*size_t(obbStruct->indices[size_t(ind)+1])+0]);
                        C3Vector w(&obbStruct->vertices[3*size_t(obbStruct->indices[size_t(ind)+2])+0]);
                        p*=shapeMRel;
                        v*=shapeMRel;
                        w*=shapeMRel;
                        v-=p;
                        w-=p;
                        for (size_t j=0;j<pts.size()/3;j++)
                        {
                            C3Vector pcPt(&pts[3*j]);
                            if (CCalcUtils::getDistance_tri_pt(p,v,w,pcPt,dist,shapeMinDistSegPt))
                            {
                                if (pcMinDistSegPt!=nullptr)
                                    pcMinDistSegPt[0]=pcTr*pcPt;
                                if (shapeMinDistSegPt!=nullptr)
                                    shapeMinDistSegPt[0]*=pcTr;
                                if (pcCaching!=nullptr)
                                    pcCaching[0]=pcCachePos;
                                if (obbCaching!=nullptr)
                                    obbCaching[0]=ind/3;
                                retVal=true;
                            }
                        }
                    }
                }
            }
        }
        if (exploreObbNode)
        {
            const CObbNode* nodes[2];
            double d[2]={dist,dist};
            CCalcUtils::isApproxDistanceSmaller_box_box_fast(pcTr,C3Vector(boxS,boxS,boxS),shapeM*obb->obbNodes[0]->boxM,obb->obbNodes[0]->boxHs,d[0]);
            CCalcUtils::isApproxDistanceSmaller_box_box_fast(pcTr,C3Vector(boxS,boxS,boxS),shapeM*obb->obbNodes[1]->boxM,obb->obbNodes[1]->boxHs,d[1]);
            if (d[0]<=d[1])
            { // we first explore the closest box
                nodes[0]=obb->obbNodes[0];
                nodes[1]=obb->obbNodes[1];
            }
            else
            {
                nodes[0]=obb->obbNodes[1];
                nodes[1]=obb->obbNodes[0];
            }
            for (size_t i=0;i<2;i++)
            {
                bool bb=getDistance_shape(boxS,boxCenter,pcM,obbStruct,nodes[i],shapeM,dist,pcMinDistSegPt,shapeMinDistSegPt,pcCaching,pcCachePos,obbCaching);
                retVal=retVal||bb;
                if (dist<=d[1])
                    break;
            }
        }
    }
    return(retVal);
}

bool CPcNode::getDistance_ptcloud(double box1Size,const C3Vector& box1Center,const C4X4Matrix& pc1M,const CPcNode* pc2Node,double box2Size,const C3Vector& box2Center,const C4X4Matrix& pc2M,double& dist,C3Vector* pc1MinDistSegPt,C3Vector* pc2MinDistSegPt,unsigned long long int* pc1Caching,unsigned long long int pc1CachePos,unsigned long long int* pc2Caching,unsigned long long int pc2CachePos) const
{
    bool retVal=false;
    if (dist==0.0)
        return(retVal);
    double pc1BoxHsp=box1Size*double(0.5001);
    double pc2BoxHsp=box2Size*double(0.5001);
    C3Vector x1(pc1M.X+pc1M.M*box1Center);
    C3Vector x2(pc2M.X+pc2M.M*box2Center);
    // Tighter, still conservative prune bound: the projection-based box-box
    // lower bound already used by the octree kernels, instead of the
    // circumscribed-sphere bound. It always underestimates the real distance,
    // so no pair that could be closer is ever discarded.
    double d=CCalcUtils::getApproxDistance_box_box_x(x1,pc1M.M,C3Vector(pc1BoxHsp,pc1BoxHsp,pc1BoxHsp),x2,pc2M.M,C3Vector(pc2BoxHsp,pc2BoxHsp,pc2BoxHsp));
    if (d<dist)
    {   // We might be closer... (the matrices are only needed from here on)
        int nodeIndexToExplore=-1;
        if (pcNodes==nullptr)
        { // PC1 can't be explored. Does it have points?
            if (pts.size()>0)
            { // yes
                if (pc2Node->pcNodes==nullptr)
                { // PC2 can't be explored either. Does it have points?
                    if (pc2Node->pts.size()>0)
                    { // yes. Check pt-pt distances:
                        C4X4Matrix m1(pc1M);
                        m1.X=x1;
                        C4X4Matrix m2(pc2M);
                        m2.X=x2;
                        double dSquared=dist*dist;
                        // Transform the second cell's points once instead of once per
                        // point pair (identical values, computed once), stored in
                        // structure-of-arrays layout for the vectorized inner loop.
                        size_t pc2PtCnt=pc2Node->pts.size()/3;
                        double pc2PtsBuf[256*3];
                        std::vector<double> pc2PtsVec;
                        double* pc2PtsT=pc2PtsBuf;
                        if (pc2PtCnt>256)
                        {
                            pc2PtsVec.resize(pc2PtCnt*3);
                            pc2PtsT=&pc2PtsVec[0];
                        }
                        for (size_t j=0;j<pc2PtCnt;j++)
                        {
                            double px=pc2Node->pts[3*j];
                            double py=pc2Node->pts[3*j+1];
                            double pz=pc2Node->pts[3*j+2];
                            pc2PtsT[j]=m2.M.axis[0].data[0]*px+m2.M.axis[1].data[0]*py+m2.M.axis[2].data[0]*pz+m2.X.data[0];
                            pc2PtsT[pc2PtCnt+j]=m2.M.axis[0].data[1]*px+m2.M.axis[1].data[1]*py+m2.M.axis[2].data[1]*pz+m2.X.data[1];
                            pc2PtsT[2*pc2PtCnt+j]=m2.M.axis[0].data[2]*px+m2.M.axis[1].data[2]*py+m2.M.axis[2].data[2]*pz+m2.X.data[2];
                        }
                        const double* pc2X=pc2PtsT;
                        const double* pc2Y=pc2PtsT+pc2PtCnt;
                        const double* pc2Z=pc2PtsT+2*pc2PtCnt;
                        for (size_t i=0;i<pts.size()/3;i++)
                        {
                            double p1x=pts[3*i];
                            double p1y=pts[3*i+1];
                            double p1z=pts[3*i+2];
                            double pt1x=m1.M.axis[0].data[0]*p1x+m1.M.axis[1].data[0]*p1y+m1.M.axis[2].data[0]*p1z+m1.X.data[0];
                            double pt1y=m1.M.axis[0].data[1]*p1x+m1.M.axis[1].data[1]*p1y+m1.M.axis[2].data[1]*p1z+m1.X.data[1];
                            double pt1z=m1.M.axis[0].data[2]*p1x+m1.M.axis[1].data[2]*p1y+m1.M.axis[2].data[2]*p1z+m1.X.data[2];
                            size_t j=0;
#ifdef PCNODE_USE_SSE2
                            __m128d vp1x=_mm_set1_pd(pt1x);
                            __m128d vp1y=_mm_set1_pd(pt1y);
                            __m128d vp1z=_mm_set1_pd(pt1z);
                            for (;j+1<pc2PtCnt;j+=2)
                            {
                                __m128d dx=_mm_sub_pd(_mm_loadu_pd(pc2X+j),vp1x);
                                __m128d dy=_mm_sub_pd(_mm_loadu_pd(pc2Y+j),vp1y);
                                __m128d dz=_mm_sub_pd(_mm_loadu_pd(pc2Z+j),vp1z);
                                __m128d vd=_mm_add_pd(_mm_add_pd(_mm_mul_pd(dx,dx),_mm_mul_pd(dy,dy)),_mm_mul_pd(dz,dz));
                                double dd[2];
                                _mm_storeu_pd(dd,vd);
                                for (size_t k=0;k<2;k++)
                                {
                                    if (dd[k]<dSquared)
                                    {
                                        dSquared=dd[k];
                                        dist=sqrtf(dd[k]);
                                        if (pc1MinDistSegPt!=nullptr)
                                            pc1MinDistSegPt[0]=C3Vector(pt1x,pt1y,pt1z);
                                        if (pc2MinDistSegPt!=nullptr)
                                            pc2MinDistSegPt[0]=C3Vector(pc2X[j+k],pc2Y[j+k],pc2Z[j+k]);
                                        if (pc1Caching!=nullptr)
                                            pc1Caching[0]=pc1CachePos;
                                        if (pc2Caching!=nullptr)
                                            pc2Caching[0]=pc2CachePos;
                                        retVal=true;
                                    }
                                }
                            }
#endif
                            for (;j<pc2PtCnt;j++)
                            {
                                double qx=pc2X[j]; double qy=pc2Y[j]; double qz=pc2Z[j];
                                double dx=qx-pt1x;
                                double dy=qy-pt1y;
                                double dz=qz-pt1z;
                                d=dx*dx+dy*dy+dz*dz;
                                if (d<dSquared)
                                {
                                    dSquared=d;
                                    dist=sqrtf(d);
                                    if (pc1MinDistSegPt!=nullptr)
                                        pc1MinDistSegPt[0]=C3Vector(pt1x,pt1y,pt1z);
                                    if (pc2MinDistSegPt!=nullptr)
                                        pc2MinDistSegPt[0]=C3Vector(qx,qy,qz);
                                    if (pc1Caching!=nullptr)
                                        pc1Caching[0]=pc1CachePos;
                                    if (pc2Caching!=nullptr)
                                        pc2Caching[0]=pc2CachePos;
                                    retVal=true;
                                }
                            }
                        }
                    }
                }
                else
                    nodeIndexToExplore=1; // PC2 can be explored
            }
        }
        else
        { // we could explore PC1 nodes...
            if (pc2Node->pcNodes==nullptr)
            { // PC2 can't be explored. Does it have points?
                if (pc2Node->pts.size()>0)
                    nodeIndexToExplore=0; // yes, explore PC1
            }
            else
            { // we could also explore PC2 nodes...
                if (box1Size>box2Size)
                    nodeIndexToExplore=0;
                else
                    nodeIndexToExplore=1;
            }
        }
        if (nodeIndexToExplore>=0)
        { // continue exploration of PC with index nodeIndexToExplore
            int otherNodeIndex=0;
            if (nodeIndexToExplore==0)
                otherNodeIndex=1;
            // Only the translation of the relative transformation is needed below
            // (to sort the child cells by distance). Compute it directly, with the
            // same operation order as getInverse()*m, without building the full
            // relative matrix.
            const C3X3Matrix& relA=(nodeIndexToExplore==0)?pc1M.M:pc2M.M;
            const C3Vector& relXA=(nodeIndexToExplore==0)?x1:x2;
            const C3Vector& relXB=(nodeIndexToExplore==0)?x2:x1;
            double relInvX[3];
            for (size_t k=0;k<3;k++)
                relInvX[k]=-(relA.axis[k].data[0]*relXA.data[0]+relA.axis[k].data[1]*relXA.data[1]+relA.axis[k].data[2]*relXA.data[2]);
            C3Vector relX;
            for (size_t k=0;k<3;k++)
                relX.data[k]=relA.axis[k].data[0]*relXB.data[0]+relA.axis[k].data[1]*relXB.data[1]+relA.axis[k].data[2]*relXB.data[2]+relInvX[k];
            const CPcNode* pcNodes[2]={this,pc2Node};
            double boxSizes[2]={box1Size,box2Size};
            const C3Vector* boxCenters[2]={&box1Center,&box2Center};
            const C4X4Matrix* pcMs[2]={&pc1M,&pc2M};
            C3Vector* pcMinDistSegPts[2]={pc1MinDistSegPt,pc2MinDistSegPt};
            unsigned long long int* pcCachings[2]={pc1Caching,pc2Caching};
            unsigned long long int pcCachePoss[2]={pc1CachePos,pc2CachePos};
            // Now check all 8 node pairs, explore closest node first:
            CFixedVector<std::pair<double,SNodeTranslation>,8> nodesToExplore;
            for (size_t i=0;i<8;i++)
            {
                SNodeTranslation nodeTranslation;
                nodeTranslation.transl=ocNodeTranslations[i]*boxSizes[nodeIndexToExplore];
                nodeTranslation.index=i;
                nodesToExplore.push_back(std::make_pair((nodeTranslation.transl-relX).getLength(),nodeTranslation));
            }
            std::sort(nodesToExplore.begin(),nodesToExplore.end());
            unsigned long long int cellPath=(pcCachePoss[nodeIndexToExplore]>>6)<<(6+3);
            unsigned long long int cellDepth=(pcCachePoss[nodeIndexToExplore]&63);
            for (size_t i=0;i<nodesToExplore.size();i++)
            {
                C3Vector transl(nodesToExplore[i].second.transl);
                size_t index=nodesToExplore[i].second.index;
                unsigned long long int cacheValueHere=cellPath|(index<<6)|(cellDepth+1);
                bool bb=pcNodes[nodeIndexToExplore]->pcNodes[index]->getDistance_ptcloud(boxSizes[nodeIndexToExplore]*0.5,boxCenters[nodeIndexToExplore][0]+transl,pcMs[nodeIndexToExplore][0],pcNodes[otherNodeIndex],boxSizes[otherNodeIndex],boxCenters[otherNodeIndex][0],pcMs[otherNodeIndex][0],dist,pcMinDistSegPts[nodeIndexToExplore],pcMinDistSegPts[otherNodeIndex],pcCachings[nodeIndexToExplore],cacheValueHere,pcCachings[otherNodeIndex],pcCachePoss[otherNodeIndex]);
                retVal=retVal||bb;
            }
        }
    }
    return(retVal);
}

bool CPcNode::getSensorDistance(double boxS,const C3Vector& boxCenter,const C4X4Matrix& pcM,const CVolumePlanes& planesIn,const CVolumePlanes& planesOut,bool fast,double& dist,C3Vector* detectPt) const
{
    bool retVal=false;
    if (dist==0.0)
        return(retVal);
    C4X4Matrix m(pcM);
    m.X+=pcM.M*boxCenter;
    double d=dist;
    if (CCalcUtils::getDistance_box_pt(m,C3Vector(boxS*0.5,boxS*0.5,boxS*0.5),true,C3Vector::zeroVector,d,nullptr,nullptr))
    { // we are closer than dist..
        if (CCalcUtils::isBoxMaybeInSensorVolume(planesIn,planesOut,m,C3Vector(boxS*0.5,boxS*0.5,boxS*0.5)))
        { // the PC box touches the sensor volume
            if (pcNodes==nullptr)
            { // no more child nodes
                for (size_t i=0;i<pts.size()/3;i++)
                { // test the pts
                    C3Vector pt(&pts[3*i]);
                    pt*=m;
                    d=pt.getLength();
                    if (d<dist)
                    { // that pt is closer..
                        if (CCalcUtils::isPointInVolume(planesIn,pt))
                        { // ..and we are inside volume1..
                            if ( (planesOut.size()==0)||(!CCalcUtils::isPointInVolume(planesOut,pt)) )
                            { // and we are outside volume2. Register pt
                                dist=d;
                                if (detectPt!=nullptr)
                                    detectPt[0]=pt;
                                retVal=true;
                                if (fast)
                                    break;
                            }
                        }
                    }
                }
            }
            else
            { // continue exploration of the PC node. Explore closer nodes first:
                CFixedVector<std::pair<double,SNodeTranslation>,8> nodesToExplore;
                for (size_t i=0;i<8;i++)
                {
                    SNodeTranslation nodeTranslation;
                    nodeTranslation.transl=ocNodeTranslations[i]*boxS;
                    nodeTranslation.index=i;
                    d=(m.X+pcM.M*nodeTranslation.transl).getLength();
                    nodesToExplore.push_back(std::make_pair(d,nodeTranslation));
                }
                std::sort(nodesToExplore.begin(),nodesToExplore.end());
                for (size_t i=0;i<nodesToExplore.size();i++)
                {
                    C3Vector transl(nodesToExplore[i].second.transl);
                    size_t index=nodesToExplore[i].second.index;
                    bool bb=pcNodes[index]->getSensorDistance(boxS*0.5,boxCenter+transl,pcM,planesIn,planesOut,fast,dist,detectPt);
                    retVal=retVal||bb;
                    if (retVal&&fast)
                        break;
                }
            }
        }
    }
    return(retVal);
}
