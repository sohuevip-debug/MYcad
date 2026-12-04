#include "MainFrame.h"
#include "Resource.h"
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <BRep_Builder.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Compound.hxx>
#include <algorithm>
#include <string>
#include <vector>

namespace {
std::string ToUtf8(const CString& value) {
 int n=WideCharToMultiByte(CP_UTF8,0,value.GetString(),-1,nullptr,0,nullptr,nullptr);
 if(n<=1) return {};
 std::string out((size_t)n,'\0');
 WideCharToMultiByte(CP_UTF8,0,value.GetString(),-1,out.data(),n,nullptr,nullptr);
 out.resize((size_t)n-1);
 return out;
}
}

BEGIN_MESSAGE_MAP(CMainFrame,CFrameWnd)
 ON_WM_CREATE()
 ON_WM_SIZE()
 ON_WM_PAINT()
 ON_WM_LBUTTONDOWN()
 ON_NOTIFY(TVN_SELCHANGED,ID_MODEL_TREE,&CMainFrame::OnTreeSelection)
 ON_COMMAND(2001,&CMainFrame::OnFileOpen)
 ON_COMMAND(2002,&CMainFrame::OnFileSave)
END_MESSAGE_MAP()

CMainFrame::CMainFrame() {
 Create(nullptr,_T("MYcad — OCCT 8.0.2"),WS_OVERLAPPEDWINDOW,CRect(80,60,1480,960));
}
int CMainFrame::OnCreate(LPCREATESTRUCT cs) {
 if(CFrameWnd::OnCreate(cs)==-1) return -1;
 m_tree.Create(WS_CHILD|WS_VISIBLE|WS_BORDER|TVS_HASLINES|TVS_LINESATROOT|TVS_HASBUTTONS|TVS_SHOWSELALWAYS,CRect(),this,ID_MODEL_TREE);
 m_properties.Create(WS_CHILD|WS_VISIBLE|WS_BORDER|LVS_REPORT|LVS_SINGLESEL,CRect(),this,ID_PROPERTIES);
 m_properties.InsertColumn(0,_T("属性"),LVCFMT_LEFT,105);
 m_properties.InsertColumn(1,_T("数值"),LVCFMT_LEFT,175);
 m_log.Create(WS_CHILD|WS_VISIBLE|WS_BORDER|ES_MULTILINE|ES_READONLY|ES_AUTOVSCROLL|WS_VSCROLL,CRect(),this,ID_LOG_OUTPUT);
 m_status.Create(_T("MYcad  |  基于 Open CASCADE Technology 8.0.2  |  Copyright © 2026"),WS_CHILD|WS_VISIBLE|SS_LEFT,CRect(),this,ID_STATUS_TEXT);
 if(!m_view.Create(this,ID_VIEWPORT)) return -1;
 Log(_T("MYcad 已启动。请选择“文件 - 打开”载入 STEP 模型。"));
 Layout();
 return 0;
}
void CMainFrame::Layout() {
 CRect rc;GetClientRect(&rc);
 const int ribbon=112, margin=8, gap=8, footer=28, logH=150, title=28;
 int bodyTop=ribbon+margin+title;
 int bodyBottom=rc.bottom-footer-logH-margin*2;
 int usable=std::max(0,rc.Width()-margin*2-gap*2);
 int left=std::max(190,(int)(usable*0.22));
 int right=std::max(230,(int)(usable*0.25));
 if(left+right+gap*2>usable){left=usable/4;right=usable/4;}
 int center=std::max(0,usable-left-right);
 int x0=margin,x1=x0+left+gap,x2=x1+center+gap;
 m_tree.MoveWindow(x0,bodyTop,left,std::max(0,bodyBottom-bodyTop));
 m_view.MoveWindow(x1,bodyTop,center,std::max(0,bodyBottom-bodyTop));
 m_properties.MoveWindow(x2,bodyTop,right,std::max(0,bodyBottom-bodyTop));
 m_properties.SetColumnWidth(0,right*2/5);
 m_properties.SetColumnWidth(1,right*3/5-8);
 int logTop=rc.bottom-footer-logH-margin;
 m_log.MoveWindow(margin,logTop,rc.Width()-margin*2,logH);
 m_status.MoveWindow(margin,rc.bottom-footer,rc.Width()-margin*2,footer);
 m_openRect=CRect(18,35,124,96);
 m_saveRect=CRect(132,35,238,96);
 Invalidate(FALSE);
}
void CMainFrame::OnSize(UINT type,int cx,int cy){CFrameWnd::OnSize(type,cx,cy);if(::IsWindow(m_tree.GetSafeHwnd()))Layout();}
void CMainFrame::OnPaint(){
 CPaintDC dc(this);CRect rc;GetClientRect(&rc);
 dc.FillSolidRect(rc,RGB(241,244,248));
 dc.FillSolidRect(CRect(0,0,rc.Width(),112),RGB(247,249,252));
 dc.FillSolidRect(CRect(0,108,rc.Width(),112),RGB(211,221,233));
 auto button=[&](CRect r,LPCTSTR label,bool primary){
  dc.FillSolidRect(r,primary?RGB(231,241,252):RGB(255,255,255));
  dc.Draw3dRect(r,RGB(187,204,224),RGB(187,204,224));
  CFont f;f.CreatePointFont(105,_T("Microsoft YaHei UI"));CFont* old=dc.SelectObject(&f);
  dc.SetBkMode(TRANSPARENT);dc.SetTextColor(RGB(42,63,87));
  dc.DrawText(label,r,DT_CENTER|DT_VCENTER|DT_SINGLELINE);dc.SelectObject(old);
 };
 CFont tab;tab.CreatePointFont(110,_T("Microsoft YaHei UI"));CFont* old=dc.SelectObject(&tab);
 dc.SetBkMode(TRANSPARENT);dc.SetTextColor(RGB(38,82,130));
 dc.TextOut(18,10,_T("文件"));dc.SelectObject(old);
 button(m_openRect,_T("打开"),true);button(m_saveRect,_T("保存"),false);
 dc.SetTextColor(RGB(105,119,139));
 dc.TextOut(18,rc.bottom-185,_T("输出日志"));
 dc.TextOut(18,120,_T("模型结构"));
 dc.TextOut(rc.Width()-250,120,_T("模型属性"));
 dc.TextOut(rc.Width()/2-35,120,_T("三维视口"));
 dc.FillSolidRect(CRect(0,rc.bottom-186,rc.Width(),rc.bottom-185),RGB(215,223,233));
}
void CMainFrame::OnLButtonDown(UINT flags,CPoint p){
 if(m_openRect.PtInRect(p)){OnFileOpen();return;}
 if(m_saveRect.PtInRect(p)){OnFileSave();return;}
 CFrameWnd::OnLButtonDown(flags,p);
}
void CMainFrame::Log(const CString& message){
 if(!::IsWindow(m_log.GetSafeHwnd()))return;
 int n=m_log.GetWindowTextLength();m_log.SetSel(n,n);m_log.ReplaceSel(message+_T("\r\n"));
}
void CMainFrame::OnFileOpen(){
 CFileDialog dlg(TRUE,_T("step"),nullptr,OFN_FILEMUSTEXIST|OFN_HIDEREADONLY,
  _T("STEP 文件 (*.step;*.stp)|*.step;*.stp|所有文件 (*.*)|*.*||"),this);
 if(dlg.DoModal()!=IDOK)return;
 ReadStep(dlg.GetPathName());
}
bool CMainFrame::ReadStep(const CString& path){
 Log(_T("正在读取: ")+path);
 STEPControl_Reader reader;
 std::string utf8=ToUtf8(path);
 IFSelect_ReturnStatus status=reader.ReadFile(utf8.c_str());
 if(status!=IFSelect_RetDone){Log(_T("错误：STEP 文件读取失败。"));AfxMessageBox(_T("无法读取 STEP 文件。"));return false;}
 reader.TransferRoots();
 std::vector<TopoDS_Shape> loaded;
 for(int i=1;i<=reader.NbShapes();++i){TopoDS_Shape s=reader.Shape(i);if(!s.IsNull())loaded.push_back(s);}
 if(loaded.empty()){Log(_T("错误：文件中没有可显示的几何体。"));return false;}
 m_shapes.swap(loaded);m_currentFile=path;
 m_view.DisplayShapes(m_shapes);RefreshTree();
 Log(_T("读取完成，根形状数量：")+CString(std::to_wstring(m_shapes.size()).c_str()));
 return true;
}
void CMainFrame::OnFileSave(){
 if(m_shapes.empty()){AfxMessageBox(_T("当前没有可保存的模型。"));return;}
 CString path=m_currentFile;
 if(path.IsEmpty()){CFileDialog dlg(FALSE,_T("step"),_T("model.step"),OFN_OVERWRITEPROMPT,_T("STEP 文件 (*.step)|*.step|所有文件 (*.*)|*.*||"),this);if(dlg.DoModal()!=IDOK)return;path=dlg.GetPathName();}
 else {int answer=AfxMessageBox(_T("保存到当前 STEP 文件？\n选择“否”可另存为。"),MB_YESNOCANCEL|MB_ICONQUESTION);if(answer==IDCANCEL)return;if(answer==IDNO){CFileDialog dlg(FALSE,_T("step"),path,OFN_OVERWRITEPROMPT,_T("STEP 文件 (*.step)|*.step|所有文件 (*.*)|*.*||"),this);if(dlg.DoModal()!=IDOK)return;path=dlg.GetPathName();}}
 if(WriteStep(path))m_currentFile=path;
}
bool CMainFrame::WriteStep(const CString& path){
 Log(_T("正在保存: ")+path);
 BRep_Builder builder;TopoDS_Compound compound;builder.MakeCompound(compound);
 for(const auto& s:m_shapes)if(!s.IsNull())builder.Add(compound,s);
 STEPControl_Writer writer;
 if(writer.Transfer(compound,STEPControl_AsIs)!=IFSelect_RetDone){Log(_T("错误：STEP 模型转换失败。"));return false;}
 std::string utf8=ToUtf8(path);
 if(writer.Write(utf8.c_str())!=IFSelect_RetDone){Log(_T("错误：STEP 文件写入失败。"));return false;}
 Log(_T("保存成功。"));return true;
}
void CMainFrame::RefreshTree(){
 m_tree.DeleteAllItems();
 HTREEITEM root=m_tree.InsertItem(_T("模型"));
 for(size_t i=0;i<m_shapes.size();++i){CString name;name.Format(_T("实体 %zu"),i+1);HTREEITEM item=m_tree.InsertItem(name,root);m_tree.SetItemData(item,(DWORD_PTR)i);}
 m_tree.Expand(root,TVE_EXPAND);
 if(!m_shapes.empty()){m_tree.SelectItem(m_tree.GetRootItem()?m_tree.GetChildItem(m_tree.GetRootItem()):nullptr);}
}
void CMainFrame::OnTreeSelection(NMHDR* hdr,LRESULT* result){
 auto* change=reinterpret_cast<NMTREEVIEW*>(hdr);HTREEITEM item=change->itemNew.hItem;
 if(item&&m_tree.GetParentItem(item)){ShowProperties((int)m_tree.GetItemData(item));}
 *result=0;
}
void CMainFrame::ShowProperties(int index){
 m_properties.DeleteAllItems();
 if(index<0||index>=(int)m_shapes.size())return;
 const TopoDS_Shape& shape=m_shapes[(size_t)index];
 auto add=[&](LPCTSTR key,const CString& value){int row=m_properties.InsertItem(m_properties.GetItemCount(),key);m_properties.SetItemText(row,1,value);};
 CString value;value.Format(_T("%d"),index+1);add(_T("序号"),value);
 Bnd_Box box;BRepBndLib::Add(shape,box);
 if(!box.IsVoid()){Standard_Real x0,y0,z0,x1,y1,z1;box.Get(x0,y0,z0,x1,y1,z1);
  value.Format(_T("%.3f, %.3f, %.3f"),x0,y0,z0);add(_T("包围盒最小"),value);
  value.Format(_T("%.3f, %.3f, %.3f"),x1,y1,z1);add(_T("包围盒最大"),value);}
 GProp_GProps volume;BRepGProp::VolumeProperties(shape,volume);value.Format(_T("%.3f"),volume.Mass());add(_T("体积"),value);
 GProp_GProps area;BRepGProp::SurfaceProperties(shape,area);value.Format(_T("%.3f"),area.Mass());add(_T("表面积"),value);
 add(_T("拓扑类型"),_T("TopoDS_Shape"));
}
