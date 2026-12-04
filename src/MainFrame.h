#pragma once
#include <afxwin.h>
#include <afxcmn.h>
#include <vector>
#include <TopoDS_Shape.hxx>
#include "OcctView.h"

class CMainFrame : public CFrameWnd {
public:
 CMainFrame();
protected:
 afx_msg int OnCreate(LPCREATESTRUCT cs);
 afx_msg void OnSize(UINT type,int cx,int cy);
 afx_msg void OnPaint();
 afx_msg void OnLButtonDown(UINT flags,CPoint point);
 afx_msg void OnTreeSelection(NMHDR* hdr,LRESULT* result);
 afx_msg void OnFileOpen();
 afx_msg void OnFileSave();
 DECLARE_MESSAGE_MAP()
private:
 void Layout();
 void Log(const CString& message);
 void RefreshTree();
 void ShowProperties(int index);
 bool ReadStep(const CString& path);
 bool WriteStep(const CString& path);
 CTreeCtrl m_tree;
 CListCtrl m_properties;
 CEdit m_log;
 CStatic m_status;
 COcctView m_view;
 CRect m_openRect,m_saveRect;
 std::vector<TopoDS_Shape> m_shapes;
 CString m_currentFile;
};
